/*
 * Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file ai_thread.cpp
 * @brief AI Camera thread: capture → detect → stream QGC
 *
 * Double-buffer async pipeline:
 *   Capture/encode thread  — runs at camera FPS (never blocked by inference)
 *   Inference worker thread — DRP-AI YOLOv8n, runs independently
 *
 * Frame flow:
 *   camera (YUYV) → YuyvToBgr → bgr_buf
 *       ├─ copy to stage_buf → inference worker (swap under lock, ~30ms async)
 *       └─ GstH264Streamer (latest detections from previous cycle)
 */
#include "ai_thread.h"
#include "camera_capture.h"
#include "yolo_detector.h"
#include "hand_landmark_detector.h"
#include "yolox_hand_detector.h"
#include "obstacle_processor.h"
#include "gst_h264_streamer.h"
#include "lock_overlay.h"
#include "control_socket.h"
#include "agent_telemetry.h"

// Phase 2: POSIX SHM fast path — pose+hand data is pushed directly to shared
// memory alongside the UDP send so gesture_classifier can skip the bridge hop.
// Header lives in the gesture_classifier source tree; the agent CMakeLists adds
// that include directory when ENABLE_AI_CAMERA=ON.
#include "rzv2h_shm/pose_shm.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <unistd.h>
#include <pthread.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <time.h>

static uint64_t now_us()
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000ULL;
}

// Detection UDP loopback on port 50010 for active-track detection_bridge_node.
// Protocol v2: magic(4B)=0x44455402 + frame_w(4B) + frame_h(4B) + num(1B)
//   per-det: x1,y1,x2,y2,conf (5×4B) + class_id (4B int)
//            + kps[17][3] (51×4B floats: x,y,vis per keypoint)
//
// Pose+keypoints UDP loopback on port 50012 for gesture pose_bridge_node.
// Protocol v3: magic(4B)=0x44455403 + frame_w(4B) + frame_h(4B) + model_size(4B)
//              + capture_ts_us(8B uint64, CLOCK_REALTIME µs) + num(1B)
//   per-det: same layout as v2
//
// Hand landmarks UDP loopback on port 50011 for gesture hand_bridge_node.
// Protocol v2h: magic(4B)=0x48414E44 + frame_w(4B) + frame_h(4B)
//               + capture_ts_us(8B uint64) + num_hands(1B)
//   per-hand: crop_x,crop_y,crop_size (3×4B int32) + lm[21][3] (63×4B floats)
static constexpr uint32_t DET_MAGIC     = 0x44455402;
static constexpr uint32_t POSE_MAGIC    = 0x44455403;  // v3: adds capture_ts_us
static constexpr uint32_t HAND_MAGIC    = 0x48414E44;  // 'H','A','N','D'
static constexpr uint16_t DET_UDP_PORT  = 50010;  // active-track detection_bridge
static constexpr uint16_t POSE_UDP_PORT = 50012;  // gesture pose_bridge (v3 with ts)
static constexpr uint16_t HAND_UDP_PORT = 50011;  // gesture hand_bridge
static constexpr uint16_t REC_UDP_PORT  = 50030;  // arm-gated recording trigger
// rec_trigger_node (qgc_track_bridge package) sends 4-byte packets here when
// VehicleStatus.arming_state crosses the armed/disarmed boundary:
//   bytes[0..2] = 'R','E','C'  (magic so stray UDP traffic is ignored)
//   bytes[3]    = 0 (disarmed) or 1 (armed)
static constexpr uint8_t  REC_MAGIC[3]  = {'R', 'E', 'C'};

static int det_sock_init()
{
    int s = socket(AF_INET, SOCK_DGRAM, 0);
    if (s < 0) return -1;
    // No SO_BROADCAST: detections go to 127.0.0.1 (same-host bridge), not the LAN.
    return s;
}

// Background thread that listens for arm-state packets from rec_trigger_node
// and toggles the local MP4 recording branch on the running streamer. Exits
// when ctx->stop becomes true; uses a 250 ms recv timeout so shutdown is
// responsive without busy-waiting.
struct RecTriggerCtx {
    AI::GstH264Streamer* streamer;
    std::atomic<bool>    stop;
};

static void* rec_trigger_listener_thread(void* arg)
{
    auto* ctx = static_cast<RecTriggerCtx*>(arg);

    int s = socket(AF_INET, SOCK_DGRAM, 0);
    if (s < 0) {
        fprintf(stderr, "[AI ERR] rec-trigger: socket() failed: %s\n",
                strerror(errno));
        return nullptr;
    }
    int one = 1;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

    struct sockaddr_in addr{};
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);  // only accept localhost
    addr.sin_port        = htons(REC_UDP_PORT);
    if (bind(s, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
        fprintf(stderr, "[AI ERR] rec-trigger: bind(127.0.0.1:%u) failed: %s\n",
                REC_UDP_PORT, strerror(errno));
        close(s);
        return nullptr;
    }

    struct timeval tv{};
    tv.tv_sec  = 0;
    tv.tv_usec = 250000;
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    fprintf(stderr,
            "[AI] rec-trigger: listening on 127.0.0.1:%u (arm-gated recording)\n",
            REC_UDP_PORT);

    while (!ctx->stop.load(std::memory_order_relaxed)) {
        uint8_t buf[16];
        ssize_t n = recv(s, buf, sizeof(buf), 0);
        if (n < 4) continue;
        if (memcmp(buf, REC_MAGIC, 3) != 0) continue;
        bool armed = (buf[3] != 0);
        if (ctx->streamer) {
            ctx->streamer->SetRecording(armed);
        }
    }

    close(s);
    fprintf(stderr, "[AI] rec-trigger: listener exit\n");
    return nullptr;
}

static void det_send(int sock, int frame_w, int frame_h,
                     const std::vector<AI::Detection>& dets)
{
    constexpr int MAX_DETS = 20;
    // per-det: x1,y1,x2,y2,conf(5×4) + class_id(4) + kps[17][3](204) = 228 bytes
    constexpr int DET_BYTES = 5 * 4 + 4 + 17 * 3 * 4;
    int num = std::min((int)dets.size(), MAX_DETS);
    const int pkt_size = 4 + 4 + 4 + 1 + num * DET_BYTES;
    uint8_t buf[4 + 4 + 4 + 1 + MAX_DETS * DET_BYTES];
    uint8_t* p = buf;

    memcpy(p, &DET_MAGIC, 4); p += 4;
    memcpy(p, &frame_w,   4); p += 4;
    memcpy(p, &frame_h,   4); p += 4;
    *p++ = (uint8_t)num;
    for (int i = 0; i < num; i++) {
        const auto& d = dets[i];
        memcpy(p, &d.bbox.x1,    4); p += 4;
        memcpy(p, &d.bbox.y1,    4); p += 4;
        memcpy(p, &d.bbox.x2,    4); p += 4;
        memcpy(p, &d.bbox.y2,    4); p += 4;
        memcpy(p, &d.confidence, 4); p += 4;
        memcpy(p, &d.class_id,   4); p += 4;
        memcpy(p, &d.kps,        17 * 3 * 4); p += 17 * 3 * 4;
    }
    struct sockaddr_in dst{};
    dst.sin_family      = AF_INET;
    dst.sin_port        = htons(DET_UDP_PORT);
    // Loopback: detection_bridge_node lives in the same root filesystem.
    // Sending to 255.255.255.255 routes via wlu1 and Linux drops the local
    // delivery, so the bridge would never see the packets.
    dst.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    sendto(sock, buf, pkt_size, 0, (struct sockaddr*)&dst, sizeof(dst));
}

// Protocol v3: send full pose data (with keypoints + capture timestamp) to
// POSE_UDP_PORT for gesture pose_bridge_node. Separate from DET_UDP_PORT so
// gesture pipeline and active-track detection_bridge can run simultaneously.
static void pose_send(int sock, int frame_w, int frame_h, int model_size,
                      uint64_t capture_ts_us,
                      const std::vector<AI::Detection>& dets)
{
    constexpr int MAX_DETS = 20;
    constexpr int DET_BYTES = 5 * 4 + 4 + 17 * 3 * 4;
    int num = std::min((int)dets.size(), MAX_DETS);
    // header: magic(4) + frame_w(4) + frame_h(4) + model_size(4) + ts(8) + num(1) = 25 bytes
    const int pkt_size = 4 + 4 + 4 + 4 + 8 + 1 + num * DET_BYTES;
    uint8_t buf[4 + 4 + 4 + 4 + 8 + 1 + MAX_DETS * DET_BYTES];
    uint8_t* p = buf;

    memcpy(p, &POSE_MAGIC,      4); p += 4;
    memcpy(p, &frame_w,         4); p += 4;
    memcpy(p, &frame_h,         4); p += 4;
    memcpy(p, &model_size,      4); p += 4;
    memcpy(p, &capture_ts_us,   8); p += 8;
    *p++ = (uint8_t)num;
    for (int i = 0; i < num; i++) {
        const auto& d = dets[i];
        memcpy(p, &d.bbox.x1,    4); p += 4;
        memcpy(p, &d.bbox.y1,    4); p += 4;
        memcpy(p, &d.bbox.x2,    4); p += 4;
        memcpy(p, &d.bbox.y2,    4); p += 4;
        memcpy(p, &d.confidence, 4); p += 4;
        memcpy(p, &d.class_id,   4); p += 4;
        memcpy(p, &d.kps,        17 * 3 * 4); p += 17 * 3 * 4;
    }
    struct sockaddr_in dst{};
    dst.sin_family      = AF_INET;
    dst.sin_port        = htons(POSE_UDP_PORT);
    dst.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    sendto(sock, buf, pkt_size, 0, (struct sockaddr*)&dst, sizeof(dst));
}

static void hand_send(int sock, int frame_w, int frame_h,
                      uint64_t capture_ts_us,
                      const std::vector<AI::HandDetection>& hands)
{
    if (hands.empty()) return;
    constexpr int MAX_HANDS = 2;
    // per-hand: crop_x(4) + crop_y(4) + crop_size(4) + lm[21][3](252) = 264 bytes
    constexpr int HAND_BYTES = 3 * 4 + 21 * 3 * 4;
    int num = std::min((int)hands.size(), MAX_HANDS);
    const int pkt_size = 4 + 4 + 4 + 8 + 1 + num * HAND_BYTES;
    uint8_t buf[4 + 4 + 4 + 8 + 1 + MAX_HANDS * HAND_BYTES];
    uint8_t* p = buf;

    memcpy(p, &HAND_MAGIC,    4); p += 4;
    memcpy(p, &frame_w,       4); p += 4;
    memcpy(p, &frame_h,       4); p += 4;
    memcpy(p, &capture_ts_us, 8); p += 8;
    *p++ = (uint8_t)num;
    for (int i = 0; i < num; i++) {
        const auto& h = hands[i];
        memcpy(p, &h.crop_x,    4); p += 4;
        memcpy(p, &h.crop_y,    4); p += 4;
        memcpy(p, &h.crop_size, 4); p += 4;
        for (int j = 0; j < 21; j++) {
            memcpy(p, &h.lm[j].x, 4); p += 4;
            memcpy(p, &h.lm[j].y, 4); p += 4;
            memcpy(p, &h.lm[j].z, 4); p += 4;
        }
    }
    struct sockaddr_in dst{};
    dst.sin_family      = AF_INET;
    dst.sin_port        = htons(HAND_UDP_PORT);
    dst.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    sendto(sock, buf, pkt_size, 0, (struct sockaddr*)&dst, sizeof(dst));
}

extern int  force_stop;
extern void ai_update_obstacle_packet(const AI::ObstacleAvoidPacket& pkt);

#ifdef ENABLE_AI_CAMERA
extern volatile bool ai_thread_running;
#endif

#define AI_LOG(fmt, ...) fprintf(stderr, "[AI] "    fmt "\n", ##__VA_ARGS__)
#define AI_ERR(fmt, ...) fprintf(stderr, "[AI ERR] " fmt "\n", ##__VA_ARGS__)


namespace AI {

/* ── Background DRP-AI model loader ────────────────────────────────── */
// Loads the YoloDetector model off the main thread so the camera+GStreamer
// pipeline can start streaming immediately without waiting for DRP-AI init.

struct ModelLoadCtx {
    YoloDetector*          det;
    HandLandmarkDetector*  hand_det;     // may be nullptr if HAND_MODEL unset
    YoloxHandDetector*     yolox_det;    // may be nullptr if HAND_MODEL_YOLOX unset (Option C)
    const char*            model_dir;
    const char*            hand_model_dir;  // "" or nullptr = skip hand model
    const char*            yolox_model_dir; // "" or nullptr = skip yolox hand detector
    std::atomic<int>       state;  // 0=loading  1=yolo_ready  2=failed
};

static void* model_load_worker(void* arg)
{
    auto* ctx = static_cast<ModelLoadCtx*>(arg);

    if (!ctx->det->Init(ctx->model_dir)) {
        ctx->state.store(2, std::memory_order_release);
        return nullptr;
    }

    // DRP-AI models load sequentially: each takes the previous model's end address as its start.
    // The driver rejects a second model load once inference is running, so all models load here,
    // before we signal ready. Chain: pose → (yolox_hand) → hand_landmark.
    uint64_t next_start = ctx->det->GetLastDrpaiAddress();

    // Option C (de-risk): load yolox_hand as a 3rd model. This exercises the 2× PreRuntime /
    // CMA coexistence — if it fails, the hand pipeline still works via the pose-wrist path.
    if (ctx->yolox_det && ctx->yolox_model_dir && ctx->yolox_model_dir[0] != '\0') {
        if (ctx->yolox_det->Init(ctx->yolox_model_dir, next_start))
            next_start = ctx->yolox_det->GetLastDrpaiAddress();
        else
            fprintf(stderr, "[AI] yolox_hand model failed to load — yolox ROI disabled\n");
    }

    if (ctx->hand_det && ctx->hand_model_dir && ctx->hand_model_dir[0] != '\0') {
        if (!ctx->hand_det->Init(ctx->hand_model_dir, next_start))
            fprintf(stderr, "[AI] Hand landmark model failed to load — hand tracking disabled\n");
    }

    ctx->state.store(1, std::memory_order_release);  // models ready — inference starts
    return nullptr;
}

/* ── Async inference state (double-buffer ping-pong) ───────────────── */

struct InferState {
    YoloDetector*         detector    = nullptr;
    HandLandmarkDetector* hand_det    = nullptr;  // may be nullptr
    YoloxHandDetector*    yolox_det   = nullptr;  // may be nullptr (Option C; HAND_MODEL_YOLOX)
    int                   w = 0, h   = 0;

    // Single-hand follow: lock onto ONE wrist and keep tracking it across frames (ignore other
    // hands that appear); when the locked wrist is gone for hand_lock_miss_max frames, re-lock the
    // most-visible remaining wrist. Position is the wrist in camera pixels.
    bool                  hand_lock_active = false;
    float                 hand_lock_x = 0.0f, hand_lock_y = 0.0f;
    int                   hand_lock_miss   = 0;
    size_t                bgr_bytes   = 0;

    // Two BGR buffers swapped atomically under lock:
    //   infer_buf — worker reads exclusively after swap
    //   stage_buf — main writes next frame; becomes infer_buf on next swap
    uint8_t*      infer_buf   = nullptr;
    uint8_t*      stage_buf   = nullptr;

    // Latest results written by worker, read by main
    std::vector<Detection>      dets;
    std::vector<HandDetection>  hand_dets;
    std::vector<AI::HandBoxOverlay> hand_boxes;   // all yolox hand boxes (HAND view, for selection)
    float         inf_ms      = 0.0f;
    int           model_size  = 0;

    // Per-hand temporal EMA tracks (HAND view) — stabilise the yolox boxes so a still hand's box
    // doesn't jitter big/small frame-to-frame. Worker-private (not shared).
    struct TrackBox { float x1, y1, x2, y2, score; int miss; };
    std::vector<TrackBox> hand_tracks;

    // Capture-time provenance so published freshness reflects the actual inference
    // frame, not publish time (a stuck inference must not republish-stale as "fresh"):
    //   stage_ts  — main sets it to the capture time of the frame it stages.
    //   result_ts — worker copies the staged frame's stage_ts alongside its results.
    uint64_t      stage_ts    = 0;
    uint64_t      result_ts   = 0;

    pthread_mutex_t mtx     = PTHREAD_MUTEX_INITIALIZER;
    pthread_cond_t  cond    = PTHREAD_COND_INITIALIZER;
    bool            pending = false;
    bool            stop    = false;
};

static void* inference_worker(void* arg)
{
    InferState* is = static_cast<InferState*>(arg);

    while (true) {
        pthread_mutex_lock(&is->mtx);
        while (!is->pending && !is->stop)
            pthread_cond_wait(&is->cond, &is->mtx);
        if (is->stop) {
            pthread_mutex_unlock(&is->mtx);
            break;
        }
        // Swap: worker takes infer_buf (latest frame), releases stage_buf back to main.
        // Capture the staged frame's timestamp now (still under lock, before main can
        // stage a newer frame) so result_ts will reflect THIS frame.
        std::swap(is->infer_buf, is->stage_buf);
        const uint64_t frame_ts = is->stage_ts;
        is->pending = false;
        pthread_mutex_unlock(&is->mtx);

        const AI::RuntimeFlags rt_w = AI::RuntimeConfig::instance().get();
        // QGC view_mode RUN-toggle — two mutually-exclusive pipelines, only ONE heavy detector per
        // frame (PreRuntimes never contend; NPU not oversubscribed):
        //   PERSON → yolov8-pose only (person boxes + optional pose skeleton); no hand pipeline.
        //   HAND   → yolox_hand → hand_landmark (hand box + optional hand skeleton); no pose.
        //            Falls back to the pose-wrist hand ROI when yolox isn't loaded.
        const bool hand_view = (rt_w.view_mode == AI::VIEW_HAND);
        const bool use_yolox = hand_view && is->yolox_det && is->yolox_det->IsReady();

        std::vector<Detection>     dets;
        std::vector<HandDetection> hand_dets;
        std::vector<AI::HandBoxOverlay> hand_boxes;   // all yolox hands → drawn as selectable boxes
        float ms = 0.0f, hand_ms = 0.0f;
        int   msz = is->detector->GetInputSize();

        // Normal Flight (demo_mode=normal): no AI overlay / no behaviour — skip ALL inference and
        // just stream video. Results stay empty → telemetry infer=0, no overlay drawn.
        const bool normal_mode = (rt_w.demo_mode == AI::DEMO_NORMAL);

        if (normal_mode) {
            // idle: no detector run this frame
            is->hand_tracks.clear();
        } else if (use_yolox) {
            // YOLOX hand detector. ALL valid boxes are exposed (drawn as selectable boxes like person
            // boxes); ONE hand is processed (landmark + follow). Selection priority:
            //   (1) the QGC-selected hand (click → RuntimeConfig.hand_sel) — followed + tracked,
            //   (2) the auto sticky-follow (stay on the same hand so a 2nd hand can't steal it),
            //   (3) the top-score box (hboxes is NMS-sorted by score).
            if (rt_w.conf_min_overridden)
                is->yolox_det->SetConfThreshold(rt_w.person_conf_min);  // QGC conf_min slider
            auto hboxes = is->yolox_det->RunOnYUYV(is->infer_buf, is->w, is->h);
            ms = is->yolox_det->GetLastInferenceMs();

            auto valid = [](const HandBox& b) {
                return (b.x2 - b.x1) >= 48.0f && (b.y2 - b.y1) >= 48.0f;
            };

            // Temporal EMA tracking: ease each track's corners toward the matched detection so a still
            // hand's box stops jittering big/small (live model noise). Match by nearest centre.
            {
                const float mgate2 = (0.15f * (float)is->w) * (0.15f * (float)is->w);
                const float A = 0.4f;   // EMA step toward the new detection
                std::vector<HandBox> news;
                for (const auto& b : hboxes) if (valid(b)) news.push_back(b);
                std::vector<bool> used(is->hand_tracks.size(), false);
                std::vector<bool> matched(news.size(), false);
                for (size_t i = 0; i < news.size(); ++i) {
                    const float ncx = 0.5f*(news[i].x1+news[i].x2), ncy = 0.5f*(news[i].y1+news[i].y2);
                    int bj = -1; float bd = mgate2;
                    for (size_t j = 0; j < is->hand_tracks.size(); ++j) {
                        if (used[j]) continue;
                        const auto& t = is->hand_tracks[j];
                        const float dx = 0.5f*(t.x1+t.x2)-ncx, dy = 0.5f*(t.y1+t.y2)-ncy;
                        const float d = dx*dx+dy*dy;
                        if (d <= bd) { bd = d; bj = (int)j; }
                    }
                    if (bj >= 0) {
                        auto& t = is->hand_tracks[bj]; used[bj]=true; matched[i]=true;
                        t.x1 += A*(news[i].x1-t.x1); t.y1 += A*(news[i].y1-t.y1);
                        t.x2 += A*(news[i].x2-t.x2); t.y2 += A*(news[i].y2-t.y2);
                        t.score = news[i].score; t.miss = 0;
                    }
                }
                for (size_t j = 0; j < is->hand_tracks.size(); ++j)
                    if (!used[j]) is->hand_tracks[j].miss++;
                is->hand_tracks.erase(std::remove_if(is->hand_tracks.begin(), is->hand_tracks.end(),
                    [](const InferState::TrackBox& t){ return t.miss > 4; }), is->hand_tracks.end());
                for (size_t i = 0; i < news.size(); ++i)
                    if (!matched[i])
                        is->hand_tracks.push_back({news[i].x1,news[i].y1,news[i].x2,news[i].y2,news[i].score,0});
            }
            for (const auto& t : is->hand_tracks)
                hand_boxes.push_back({t.x1, t.y1, t.x2, t.y2, t.score, false});

            // Pick exactly ONE smoothed hand to process (landmark ~20ms, never per-hand):
            //   locked (hand_sel) → the locked hand, tracked by nearest-box. In the RC demo
            //     (hand_await) a lost box releases the lock AT ONCE so the else-branch re-locks the
            //     best remaining hand next frame (no hover/hold delay — the yolox box-tracker's own
            //     4-miss persistence is the only debounce). A manual (QGC) lock, with no auto
            //     re-acquire, is held ~1 s (hand_lock_miss) through a flicker before releasing.
            //   not locked        → the highest-score hand (may switch frame-to-frame).
            int sel = -1;
            if (rt_w.hand_sel_active) {
                const float gate2 = (0.30f * (float)is->w) * (0.30f * (float)is->w);
                float bd = gate2;
                for (size_t i = 0; i < hand_boxes.size(); ++i) {
                    const auto& b = hand_boxes[i];
                    const float dx = 0.5f*(b.x1+b.x2)-rt_w.hand_sel_x, dy = 0.5f*(b.y1+b.y2)-rt_w.hand_sel_y;
                    const float d = dx*dx+dy*dy;
                    if (d <= bd) { bd = d; sel = (int)i; }
                }
                if (sel >= 0) {
                    is->hand_lock_miss = 0;
                } else if (rt_w.hand_await) {
                    // RC demo: release immediately → best remaining hand re-locks next frame.
                    AI::RuntimeConfig::instance().update([](AI::RuntimeFlags& f) { f.hand_sel_active = false; });
                } else if (++is->hand_lock_miss > 30) {
                    // Manual lock (no auto re-acquire): hold ~1 s through a flicker, then release.
                    AI::RuntimeConfig::instance().update([](AI::RuntimeFlags& f) { f.hand_sel_active = false; });
                }
            } else {
                float bs = -1.0f;
                for (size_t i = 0; i < hand_boxes.size(); ++i)
                    if (hand_boxes[i].score > bs) { bs = hand_boxes[i].score; sel = (int)i; }
                // RC hand-demo "wait for best hand" (hand_await, set by qgc_track_bridge while
                // armed+OFFBOARD): auto-lock the highest-score hand the instant one appears. This
                // acquires on arm AND RE-acquires the moment the previous lock released above, so a
                // hidden hand hands control to whatever hand shows up next — never a dead lock.
                if (rt_w.hand_await && sel >= 0) {
                    const auto& b = hand_boxes[sel];
                    const float cx = 0.5f*(b.x1+b.x2), cy = 0.5f*(b.y1+b.y2);
                    AI::RuntimeConfig::instance().update([&](AI::RuntimeFlags& f) {
                        f.hand_sel_active = true; f.hand_sel_x = cx; f.hand_sel_y = cy; });
                }
            }
            if (sel >= 0) {
                const auto& b = hand_boxes[sel];
                if (rt_w.hand_sel_active) {           // LOCKED → green + draw only this hand; track it
                    hand_boxes[sel].selected = true;
                    AI::RuntimeConfig::instance().update([&](AI::RuntimeFlags& f) {
                        f.hand_sel_x = 0.5f*(b.x1+b.x2); f.hand_sel_y = 0.5f*(b.y1+b.y2); });
                }
                if (is->hand_det && is->hand_det->IsReady()) {
                    auto hd = is->hand_det->RunFromBox(is->infer_buf, is->w, is->h,
                                                       b.x1, b.y1, b.x2, b.y2);
                    if (hd.valid) {
                        hand_dets.push_back(hd);
                        // Tighten the drawn box to the LANDMARK bbox (the 21 keypoints) so it hugs the
                        // real hand instead of the looser yolox box. +8% pad so fingertips aren't clipped.
                        float mnx=1e30f, mny=1e30f, mxx=-1e30f, mxy=-1e30f;
                        for (int j=0; j<21; ++j) {
                            const float X = hd.crop_x + hd.lm[j].x * hd.crop_size;
                            const float Y = hd.crop_y + hd.lm[j].y * hd.crop_size;
                            if (std::isfinite(X) && std::isfinite(Y)) {
                                mnx=std::min(mnx,X); mxx=std::max(mxx,X);
                                mny=std::min(mny,Y); mxy=std::max(mxy,Y);
                            }
                        }
                        if (mxx>mnx && mxy>mny) {
                            const float px=(mxx-mnx)*0.08f, py=(mxy-mny)*0.08f;
                            hand_boxes[sel].x1=mnx-px; hand_boxes[sel].y1=mny-py;
                            hand_boxes[sel].x2=mxx+px; hand_boxes[sel].y2=mxy+py;
                        }
                    }
                    hand_ms = is->hand_det->GetLastInferenceMs();
                }
            }
        } else {
        // DRP-AI YOLO pose inference (~35ms) — no lock held
        dets = is->detector->RunOnYUYV(is->infer_buf, is->w, is->h);
        ms   = is->detector->GetLastInferenceMs();
        msz  = is->detector->GetInputSize();

        // This branch runs the pose model. Hand (pose-wrist → hand_landmark) runs only when this is
        // the HAND view's yolox-less fallback, or a hand_tilt demo needs attitude data; PERSON view
        // never runs the hand pipeline. Skipping it saves the ~20ms DRP-AI call; SHM consumers drop
        // stale frames via their freshness gates so "no hand data" is safe.
        const bool run_hand = hand_view || (rt_w.demo_mode == AI::DEMO_HAND_TILT);

        // Hand landmark: single-hand FOLLOW. Collect all visible wrists (kps[9]=L, kps[10]=R across
        // every person), then track ONE: stay locked on the wrist nearest the previous lock even if
        // another hand has higher visibility; if the locked wrist is gone for a few frames, re-lock
        // the most-visible remaining wrist. Only the followed wrist runs the landmark model (1/frame).
        if (run_hand && is->hand_det && is->hand_det->IsReady()) {
            const float sx = (float)is->w / (float)msz;
            const float sy = (float)is->h / (float)msz;
            static constexpr float KPS_VIS = 0.4f;
            static constexpr int WRIST_IDXS[] = {9, 10};   // L wrist, R wrist
            static constexpr int ELBOW_IDXS[] = {7, 8};    // L elbow, R elbow
            // A re-appearing wrist counts as "the same hand" if within this fraction of frame width
            // of the last lock; the lock survives up to kLockMissMax frames with no match.
            const float    lock_dist  = 0.30f * (float)is->w;
            const float    lock_dist2 = lock_dist * lock_dist;
            static constexpr int kLockMissMax = 10;

            struct WristCand { float wx, wy, ex, ey; bool ev; float vis; };
            std::vector<WristCand> cands;
            for (const auto& d : dets) {
                if (d.class_id != 0) continue;
                for (int wi = 0; wi < 2; ++wi) {
                    const int wk = WRIST_IDXS[wi], ek = ELBOW_IDXS[wi];
                    const float wv = d.kps[wk][2];
                    if (!(wv >= KPS_VIS)) continue;           // NaN-safe: rejects low vis AND NaN
                    const float wx = d.kps[wk][0] * sx, wy = d.kps[wk][1] * sy;
                    if (!std::isfinite(wx) || !std::isfinite(wy)) continue;  // never poison the lock
                    const float ex = d.kps[ek][0] * sx, ey = d.kps[ek][1] * sy;
                    const bool  ev = (d.kps[ek][2] >= KPS_VIS) &&
                                     std::isfinite(ex) && std::isfinite(ey);
                    cands.push_back({ wx, wy, ex, ey, ev, wv });
                }
            }

            const WristCand* sel = nullptr;
            if (is->hand_lock_active) {
                // Follow: nearest candidate to the previous lock, within the gate.
                float best_d2 = lock_dist2;
                for (const auto& c : cands) {
                    const float dx = c.wx - is->hand_lock_x, dy = c.wy - is->hand_lock_y;
                    const float d2 = dx * dx + dy * dy;
                    if (d2 <= best_d2) { best_d2 = d2; sel = &c; }
                }
                if (sel) { is->hand_lock_miss = 0; }
                else if (++is->hand_lock_miss > kLockMissMax) { is->hand_lock_active = false; }
            }
            if (!is->hand_lock_active && !cands.empty()) {
                // (Re)acquire: lock the most-visible wrist.
                for (const auto& c : cands)
                    if (!sel || c.vis > sel->vis) sel = &c;
                is->hand_lock_active = true;
                is->hand_lock_miss   = 0;
            }
            if (sel) {
                is->hand_lock_x = sel->wx;
                is->hand_lock_y = sel->wy;
                auto hd = is->hand_det->Run(is->infer_buf, is->w, is->h,
                                            sel->wx, sel->wy, sel->ex, sel->ey, sel->ev);
                if (hd.valid) hand_dets.push_back(hd);
                hand_ms = is->hand_det->GetLastInferenceMs();
            }
        }
        }  // end pose-mode branch

        // Telemetry (→ QGC via control socket). The QGC labels the two fields "Infer pose" and
        // "Infer hand". In HAND view the pose model does NOT run — yolox is the hand-pipeline's
        // detector — so report pose=0 and fold yolox+landmark into the hand latency, making it
        // visible that pose inference was skipped. PERSON view reports pose + (demo) hand as-is.
        if (use_yolox) AI::Telemetry::instance().set_infer(0.0f, ms + hand_ms);
        else           AI::Telemetry::instance().set_infer(ms, hand_ms);

        pthread_mutex_lock(&is->mtx);
        is->dets       = std::move(dets);
        is->hand_dets  = std::move(hand_dets);
        is->hand_boxes = std::move(hand_boxes);
        is->inf_ms     = ms;
        is->model_size = msz;
        is->result_ts  = frame_ts;   // capture time of the frame these results came from
        pthread_mutex_unlock(&is->mtx);
    }
    return nullptr;
}

/* ── Digital zoom (B3) ──────────────────────────────────────────────────
 * Center-crop (w/zoom × h/zoom) and nearest-neighbour rescale back to w×h, in-place via `scratch`.
 * Applied to the BGR frame right after capture so BOTH DRP-AI inference and the QGC encode see the
 * zoomed image (the C270 has no optical zoom). zoom<=1.0 → no-op (full frame). */
static void apply_digital_zoom(uint8_t* bgr, uint8_t* scratch, int w, int h, float zoom)
{
    if (!bgr || !scratch || zoom <= 1.01f) return;
    if (zoom > 4.0f) zoom = 4.0f;
    int cw = (int)(w / zoom), ch = (int)(h / zoom);
    if (cw < 1) cw = 1;
    if (ch < 1) ch = 1;
    const int ox = (w - cw) / 2, oy = (h - ch) / 2;
    for (int dy = 0; dy < h; ++dy) {
        const int sy = oy + (int)((int64_t)dy * ch / h);
        const uint8_t* srow = bgr + (size_t)sy * w * 3;
        uint8_t* drow = scratch + (size_t)dy * w * 3;
        for (int dx = 0; dx < w; ++dx) {
            const int sx = ox + (int)((int64_t)dx * cw / w);
            const uint8_t* sp = srow + (size_t)sx * 3;
            uint8_t* dp = drow + (size_t)dx * 3;
            dp[0] = sp[0]; dp[1] = sp[1]; dp[2] = sp[2];
        }
    }
    memcpy(bgr, scratch, (size_t)w * h * 3);
}

/* ── Thread entry point ─────────────────────────────────────────────── */

void* ai_camera_thread_func(void* arg)
{
    const AiThreadConfig* cfg =
        arg ? static_cast<const AiThreadConfig*>(arg) : nullptr;
    AiThreadConfig defaults = AiThreadDefaultConfig();
    if (!cfg) cfg = &defaults;

    AI_LOG("AI Camera Thread starting (core=%d)", cfg->cpu_core);

    // Start the QGC lock-overlay UDP listener (loopback only, port 50013).
    // Idempotent — safe to call again on re-entry. Failure is non-fatal:
    // the rest of the AI/streaming pipeline keeps working without the
    // cyan-box highlight.
    if (!AI::LockOverlay::instance().start()) {
        AI_LOG("Warning: lock_overlay UDP listener failed to start "
               "(port %d already in use?)", AI::LOCK_OVERLAY_PORT);
    }

    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    CPU_SET(cfg->cpu_core, &cpuset);
    if (pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset) != 0)
        AI_LOG("Warning: could not pin to core %d", cfg->cpu_core);

    // ── Stage 1: Camera (fast) ────────────────────────────────────────
    CameraCapture camera;
    if (!camera.Init(cfg->camera_device, cfg->camera_width, cfg->camera_height,
                     cfg->camera_fps)) {
        AI_ERR("Failed to open camera %s", cfg->camera_device);
        return nullptr;
    }
    const int    cam_w    = camera.GetWidth();
    const int    cam_h    = camera.GetHeight();
    const size_t bgr_size = (size_t)cam_w * cam_h * 3;

    uint8_t* bgr_buf = new (std::nothrow) uint8_t[bgr_size];
    if (!bgr_buf) {
        AI_ERR("Failed to alloc frame buffer");
        camera.Release();
        return nullptr;
    }
    uint8_t* zoom_buf = new (std::nothrow) uint8_t[bgr_size];  // scratch for digital zoom (B3)

    // ── Stage 2: QGC H.264 streamer (fast — starts before model load) ─
    // Starting GStreamer pipeline here so video appears on QGC immediately.
    // Detections will be empty until the DRP-AI model finishes loading.
    GstH264Streamer* qgc_streamer = nullptr;
    if (cfg->qgc_dest_ip && cfg->qgc_dest_ip[0] != '\0') {
        qgc_streamer = new (std::nothrow) GstH264Streamer();
        if (qgc_streamer) {
            GstH264Streamer::Config qcfg;
            qcfg.dest_ip     = cfg->qgc_dest_ip;
            qcfg.dest_port   = 5600;
            qcfg.bitrate     = cfg->qgc_bitrate;
            qcfg.fps         = cfg->camera_fps;
            qcfg.skip_frames   = cfg->stream_fps_div;
            qcfg.use_h265      = cfg->qgc_h265;
            qcfg.idr_interval  = cfg->qgc_idr_interval;
            qcfg.record_dir        = cfg->qgc_record_dir ? cfg->qgc_record_dir : "";
            qcfg.record_segment_s  = cfg->qgc_record_segment_s;
            qcfg.record_max_files  = cfg->qgc_record_max_files;
            if (!qgc_streamer->Init(qcfg, cam_w, cam_h)) {
                AI_ERR("Failed to init QGC H.264 streamer");
                delete qgc_streamer;
                qgc_streamer = nullptr;
            }
        }
    }

    // ── Arm-gated recording trigger ────────────────────────────────────
    // rec_trigger_node (qgc_track_bridge) watches /fmu/out/vehicle_status
    // and sends a 4-byte UDP packet to 127.0.0.1:50030 whenever
    // arming_state crosses ARMED ↔ DISARMED. Recording follows that signal
    // — only writes to disk while the drone is armed.
    // Skip the listener entirely if recording is disabled (record_dir
    // empty) since SetRecording() would be a no-op anyway.
    // Runtime control + telemetry bridge to the custom QGC (Phase B/C). A bind failure means QGC can
    // no longer drive view_mode/demo_mode — make it LOUD, and FATAL when
    // CONTROL_SOCKET_REQUIRED=1 (QGC-control deployments), matching the RZV_SHM_REQUIRED pattern below.
    AI::ControlSocket control_socket;
    if (!control_socket.start()) {
        const char* port = std::getenv("CONTROL_UDP_PORT");
        fprintf(stderr, "[ctrl] WARNING: control socket did NOT start — QGC view_mode/demo_mode "
                        "switching is DISABLED (bind failure on UDP %s; see [ctrl] error above)\n",
                (port && port[0]) ? port : "50020");
        const char* req = std::getenv("CONTROL_SOCKET_REQUIRED");
        if (req && req[0] == '1') {
            fprintf(stderr, "[ctrl] CONTROL_SOCKET_REQUIRED=1 → fatal: exiting so systemd restarts the agent\n");
            std::exit(1);
        }
    }

    RecTriggerCtx rec_ctx{};
    rec_ctx.streamer = qgc_streamer;
    rec_ctx.stop.store(false);
    pthread_t rec_tid = 0;
    bool rec_thread_running = false;
    if (qgc_streamer && cfg->qgc_record_dir && cfg->qgc_record_dir[0] != '\0') {
        if (pthread_create(&rec_tid, nullptr,
                           rec_trigger_listener_thread, &rec_ctx) == 0) {
            rec_thread_running = true;
        } else {
            AI_ERR("Failed to spawn rec-trigger listener thread (errno=%d)", errno);
        }
    }
    // ── Stage 3: Detection + pose + hand landmark UDP sockets ────────
    int det_sock  = det_sock_init();  // port 50010: active-track detection_bridge
    int pose_sock = det_sock_init();  // port 50012: gesture pose_bridge (v3 + ts)
    int hand_sock = det_sock_init();  // port 50011: gesture hand_bridge
    if (det_sock  < 0) AI_ERR("Failed to create detection UDP socket");
    else AI_LOG("Detection UDP on port %d", DET_UDP_PORT);
    if (pose_sock < 0) AI_ERR("Failed to create pose UDP socket");
    else AI_LOG("Pose UDP on port %d", POSE_UDP_PORT);
    if (hand_sock < 0) AI_ERR("Failed to create hand landmark UDP socket");
    else AI_LOG("Hand landmark UDP on port %d", HAND_UDP_PORT);

    // ── Stage 3b: SHM fast path ───────────────────────────────────────
    // Publish pose+hand into POSIX shared memory in parallel with UDP so
    // gesture_classifier can bypass the bridge hop when pose_source:=shm.
    // Open-or-reset (no O_TRUNC) with odd/even epoch handshake so a live
    // consumer can detect the restart without SIGBUS.
    //
    // Failure handling is controlled by RZV_SHM_REQUIRED (set in
    // /etc/default/custom_xrce_agent):
    //   RZV_SHM_REQUIRED=1 → fatal: std::exit(1) causes systemd to restart
    //                        custom_xrce_agent.service; PartOf=/BindsTo= in
    //                        ros2-gesture.service propagates the restart so
    //                        both services get a fresh SHM init attempt.
    //   (default/unset)    → non-fatal: UDP-only mode continues; the gesture
    //                        SHM path stalls but QGC/active-track are unaffected.
    rzv2h_shm::ShmPoseQueue* pose_shm_q =
        rzv2h_shm::shm_producer_open<rzv2h_shm::ShmPoseQueue>(
            rzv2h_shm::kPoseShmName);
    rzv2h_shm::ShmHandQueue* hand_shm_q =
        rzv2h_shm::shm_producer_open<rzv2h_shm::ShmHandQueue>(
            rzv2h_shm::kHandShmName);
    if (pose_shm_q && hand_shm_q) {
        AI_LOG("SHM queues ready: %s %s",
               rzv2h_shm::kPoseShmName, rzv2h_shm::kHandShmName);
    } else {
        rzv2h_shm::shm_producer_close(pose_shm_q);
        rzv2h_shm::shm_producer_close(hand_shm_q);
        pose_shm_q = nullptr;
        hand_shm_q = nullptr;
        const char* req = std::getenv("RZV_SHM_REQUIRED");
        if (req && req[0] == '1' && req[1] == '\0') {
            AI_ERR("SHM queue init failed — RZV_SHM_REQUIRED=1, "
                   "exiting so systemd restarts both services");
            std::exit(1);
        }
        AI_ERR("SHM queue init failed — continuing UDP only "
               "(set RZV_SHM_REQUIRED=1 to make fatal)");
    }

    // ── Stage 4: DRP-AI model load in background ──────────────────────
    // Model loading takes 5–15 s on first boot (DRP-AI TVM JIT compile).
    // We spawn a loader thread so the video stream above is already live
    // while the model is being initialised.
    const char* hand_model_dir  = std::getenv("HAND_MODEL");        // "" or unset = disabled
    const char* yolox_model_dir = std::getenv("HAND_MODEL_YOLOX");  // "" or unset = disabled (Option C)

    ModelLoadCtx mctx;
    mctx.det             = new (std::nothrow) YoloDetector();
    mctx.hand_det        = (hand_model_dir && hand_model_dir[0])
                           ? new (std::nothrow) HandLandmarkDetector() : nullptr;
    mctx.yolox_det       = (yolox_model_dir && yolox_model_dir[0])
                           ? new (std::nothrow) YoloxHandDetector() : nullptr;
    mctx.model_dir       = cfg->model_dir;
    mctx.hand_model_dir  = hand_model_dir ? hand_model_dir : "";
    mctx.yolox_model_dir = yolox_model_dir ? yolox_model_dir : "";
    mctx.state.store(0, std::memory_order_relaxed);
    pthread_t load_tid = {};
    if (!mctx.det) {
        AI_ERR("Failed to alloc YoloDetector");
        mctx.state.store(2, std::memory_order_relaxed);
    } else {
        pthread_create(&load_tid, nullptr, model_load_worker, &mctx);
    }
    // ── Async inference state (allocated upfront; worker starts later) ─
    InferState is;
    is.w         = cam_w;
    is.h         = cam_h;
    is.bgr_bytes = bgr_size;
    is.infer_buf = new (std::nothrow) uint8_t[bgr_size];
    is.stage_buf = new (std::nothrow) uint8_t[bgr_size];
    if (!is.infer_buf || !is.stage_buf) {
        AI_ERR("Failed to alloc inference double-buffers");
        // Non-fatal — inference disabled, streaming continues
        delete[] is.infer_buf; is.infer_buf = nullptr;
        delete[] is.stage_buf; is.stage_buf = nullptr;
    }

    pthread_attr_t infer_attr;
    pthread_attr_init(&infer_attr);
    pthread_attr_setschedpolicy(&infer_attr, SCHED_FIFO);
    struct sched_param infer_sched{};
    infer_sched.sched_priority = 40;
    pthread_attr_setschedparam(&infer_attr, &infer_sched);
    pthread_attr_setinheritsched(&infer_attr, PTHREAD_EXPLICIT_SCHED);
    // Pin inference to the next core after the capture thread so SCHED_FIFO prio-40
    // preemption stays isolated to its own core and doesn't starve the camera thread.
    // With capture on core 2 and inference on core 3, both can run in parallel
    // and cores 0-1 remain fully free for ROS2 / SLAM.
    const int infer_core = (cfg->cpu_core + 1) % 4;
    cpu_set_t infer_cpuset;
    CPU_ZERO(&infer_cpuset);
    CPU_SET(infer_core, &infer_cpuset);
    pthread_attr_setaffinity_np(&infer_attr, sizeof(cpu_set_t), &infer_cpuset);

    pthread_t      infer_tid     = {};
    bool           infer_started = false;

    ObstacleConfig obs_cfg;
    obs_cfg.roi_left_ratio      = 0.0f;
    obs_cfg.roi_right_ratio     = 1.0f;
    obs_cfg.steer_gain          = 1.2f;
    obs_cfg.slow_distance       = 3.0f;
    obs_cfg.slow_speed          = -0.3f;
    obs_cfg.person_only         = true;
    obs_cfg.stairs_class_ids[0] = 73;
    obs_cfg.stairs_class_ids[1] = 39;

    AI_LOG("Streaming started: %dx%d@%dfps — DRP-AI model loading in background",
           cam_w, cam_h, cfg->camera_fps);

    uint32_t frame_count = 0;

    // ── Static-image test route (reproducible testing without posing in the live scene) ──────
    // RZV_TEST_IMAGE=<raw BGR file, cam_w*cam_h*3 bytes>: replace EVERY captured frame with it
    //   (feeds both inference and the encoded stream). RZV_SNAPSHOT=<path>: dump the first real
    //   captured frame to that file (to mint a test image from the live camera), then continue.
    std::vector<uint8_t> test_img;
    if (const char* tp = getenv("RZV_TEST_IMAGE")) {
        FILE* f = fopen(tp, "rb");
        if (f) {
            test_img.resize(bgr_size);
            const size_t n = fread(test_img.data(), 1, bgr_size, f);
            fclose(f);
            if (n == bgr_size) AI_LOG("TEST IMAGE active: %s — live camera bypassed", tp);
            else { AI_ERR("TEST IMAGE %s wrong size (%zu != %zu) — ignored", tp, n, bgr_size); test_img.clear(); }
        } else {
            AI_ERR("TEST IMAGE %s not found — using live camera", tp);
        }
    }
    const char* snap_path = getenv("RZV_SNAPSHOT");
    bool snap_done = false;

    // ── Main loop: capture + stream @ camera FPS ──────────────────────
    while (!force_stop
#ifdef ENABLE_AI_CAMERA
           && ai_thread_running
#endif
    ) {
        // Check if DRP-AI model just finished loading (one-time transition)
        if (!infer_started) {
            int st = mctx.state.load(std::memory_order_acquire);
            if (st == 1 && is.infer_buf && is.stage_buf) {
                is.detector = mctx.det;
                is.hand_det = mctx.hand_det;  // may be nullptr; worker checks IsReady()
                is.yolox_det = mctx.yolox_det;  // may be nullptr (Option C)
                if (pthread_create(&infer_tid, &infer_attr, inference_worker, &is) != 0)
                    pthread_create(&infer_tid, nullptr, inference_worker, &is);
                infer_started = true;
                AI_LOG("DRP-AI model ready — inference active%s",
                       (is.hand_det ? " (hand landmark ready)" : ""));
            } else if (st == 2) {
                AI_ERR("DRP-AI model failed to load — streaming without AI");
                infer_started = true;  // stop polling
                if (load_tid) pthread_join(load_tid, nullptr);
            }
        }

        // GrabFrame handles MJPEG (libjpeg lenient decode) and YUYV transparently.
        if (!camera.GrabFrame(bgr_buf)) {
            usleep(1000);
            continue;
        }

        // Snapshot the live frame (mint a test image), then optionally replace the frame with a
        // static test image so detection + stream are fully reproducible.
        if (snap_path && !snap_done) {
            FILE* f = fopen(snap_path, "wb");
            if (f) { fwrite(bgr_buf, 1, bgr_size, f); fclose(f);
                     AI_LOG("SNAPSHOT saved: %s (%zux%zu BGR)", snap_path, (size_t)cam_w, (size_t)cam_h); }
            snap_done = true;
        }
        if (!test_img.empty()) memcpy(bgr_buf, test_img.data(), bgr_size);

        // Digital zoom (B3): center-crop+rescale before inference + encode (QGC video_zoom).
        apply_digital_zoom(bgr_buf, zoom_buf, cam_w, cam_h,
                           AI::RuntimeConfig::instance().get().video_zoom);

        // Submit to inference worker (non-blocking, skip if busy or not ready)
        if (is.detector && is.infer_buf) {
            pthread_mutex_lock(&is.mtx);
            if (!is.pending) {
                memcpy(is.stage_buf, bgr_buf, bgr_size);
                is.stage_ts = now_us();   // capture time of the frame being staged
                is.pending = true;
                pthread_cond_signal(&is.cond);
            }
            pthread_mutex_unlock(&is.mtx);
        }

        // Snapshot latest detections (empty until model loads)
        std::vector<Detection>     cur_dets;
        std::vector<HandDetection> cur_hand_dets;
        std::vector<AI::HandBoxOverlay> cur_hand_boxes;
        float    cur_inf_ms     = 0.0f;
        int      cur_model_size = 0;
        uint64_t cur_result_ts  = 0;
        if (is.detector) {
            pthread_mutex_lock(&is.mtx);
            cur_dets       = is.dets;
            cur_hand_dets  = is.hand_dets;
            cur_hand_boxes = is.hand_boxes;
            cur_inf_ms     = is.inf_ms;
            cur_model_size = is.model_size;
            cur_result_ts  = is.result_ts;
            pthread_mutex_unlock(&is.mtx);
        }

        // Capture timestamp = capture time of the inference frame these detections came
        // from (NOT publish time), so a stuck inference republishes a STALE ts that the
        // consumer's freshness gate can catch. Fall back to now() only before the first
        // inference completes (detections are empty then anyway).
        // SCOPE: this fixes freshness for the SHM consumers (hand_attitude_controller stale
        // gate). The UDP bridge path (pose_bridge/hand_bridge → gesture_classifier) still
        // stamps header.stamp=now() and does NOT drop on frame-time staleness — enforcing
        // that on the UDP gesture path is out of scope here (separate change).
        uint64_t capture_ts = cur_result_ts ? cur_result_ts : now_us();

        // Obstacle avoidance → CR8 via RPMsg
        ObstacleAvoidPacket pkt = Process_Obstacles(
            cur_dets, cur_model_size, cur_model_size, obs_cfg);
        ai_update_obstacle_packet(pkt);

        // Detections → active-track detection_bridge (port 50010, no timestamp)
        if (det_sock >= 0)
            det_send(det_sock, cam_w, cam_h, cur_dets);

        // Pose+keypoints → gesture pose_bridge (port 50012, v3 with timestamp)
        if (pose_sock >= 0)
            pose_send(pose_sock, cam_w, cam_h, cur_model_size, capture_ts, cur_dets);

        // Pose → SHM (gesture_classifier fast path, in parallel with UDP)
        if (pose_shm_q && cur_model_size > 0) {
            rzv2h_shm::ShmPoseFrame frame{};
            frame.capture_ts_us = capture_ts;
            frame.frame_w       = static_cast<uint32_t>(cam_w);
            frame.frame_h       = static_cast<uint32_t>(cam_h);
            frame.model_size    = static_cast<uint32_t>(cur_model_size);
            const int nd = std::min(static_cast<int>(cur_dets.size()),
                                    rzv2h_shm::SHM_MAX_DETS);
            frame.num_dets = static_cast<uint8_t>(nd);
            for (int i = 0; i < nd; ++i) {
                const auto& d = cur_dets[i];
                auto& s       = frame.dets[i];
                s.x1          = d.bbox.x1;
                s.y1          = d.bbox.y1;
                s.x2          = d.bbox.x2;
                s.y2          = d.bbox.y2;
                s.confidence  = d.confidence;
                s.class_id    = static_cast<uint32_t>(d.class_id);
                static_assert(sizeof(s.kps) == sizeof(d.kps),
                              "ShmDetection.kps layout must match AI::Detection.kps");
                std::memcpy(s.kps, d.kps, sizeof(s.kps));
            }
            if (!pose_shm_q->push(frame)) {
                static uint32_t pose_drops = 0;
                if ((++pose_drops & 0x3Fu) == 1u)
                    AI_LOG("SHM pose drop #%u (ring full)", pose_drops);
            }
        }

        // Hand landmarks → gesture hand_bridge (port 50011, with timestamp)
        if (hand_sock >= 0 && !cur_hand_dets.empty())
            hand_send(hand_sock, cam_w, cam_h, capture_ts, cur_hand_dets);

        // Hand → SHM (gesture_classifier fast path, in parallel with UDP)
        // Unlock releases motor control: in the hand-tilt demo, only feed a hand to the controller
        // when one is LOCKED (hand_sel_active). Unlocked → no hand SHM → the hand_attitude controller
        // loses the hand → HOLD (thrust 0, motors idle). Other modes are unaffected.
        const AI::RuntimeFlags rt_shm = AI::RuntimeConfig::instance().get();
        const bool hand_demo_locked = (rt_shm.demo_mode != AI::DEMO_HAND_TILT) || rt_shm.hand_sel_active;
        if (hand_shm_q && !cur_hand_dets.empty() && hand_demo_locked) {
            rzv2h_shm::ShmHandFrame frame{};
            frame.capture_ts_us = capture_ts;
            frame.frame_w       = static_cast<uint32_t>(cam_w);
            frame.frame_h       = static_cast<uint32_t>(cam_h);
            const int nh = std::min(static_cast<int>(cur_hand_dets.size()),
                                    rzv2h_shm::SHM_MAX_HANDS);
            frame.num_hands = static_cast<uint8_t>(nh);
            for (int i = 0; i < nh; ++i) {
                const auto& h = cur_hand_dets[i];
                auto& s       = frame.hands[i];
                s.crop_x      = h.crop_x;
                s.crop_y      = h.crop_y;
                s.crop_size   = h.crop_size;
                for (int j = 0; j < 21; ++j) {
                    s.lm[j].x = h.lm[j].x;
                    s.lm[j].y = h.lm[j].y;
                    s.lm[j].z = h.lm[j].z;
                }
            }
            if (!hand_shm_q->push(frame)) {
                static uint32_t hand_drops = 0;
                if ((++hand_drops & 0x3Fu) == 1u)
                    AI_LOG("SHM hand drop #%u (ring full)", hand_drops);
            }
        }

        // QGC H.264 stream (bbox + body skeleton + hand skeleton rendered inside SendFrame).
        // Convert the heavy HandDetection → lightweight HandOverlay here (the only TU that
        // includes the DRP-AI hand detector header); the streamer/draw path never sees it.
        if (qgc_streamer) {
            std::vector<AI::HandOverlay> hand_ovl;
            hand_ovl.reserve(cur_hand_dets.size());
            for (const auto& h : cur_hand_dets) {
                if (!h.valid || h.crop_size <= 0) continue;
                // Fail-closed: drop a hand with any non-finite landmark so a model glitch
                // never reaches the float→int cast in the draw path.
                bool finite = true;
                for (int j = 0; j < 21 && finite; ++j)
                    finite = std::isfinite(h.lm[j].x) && std::isfinite(h.lm[j].y);
                if (!finite) continue;
                AI::HandOverlay o;
                o.crop_x = h.crop_x; o.crop_y = h.crop_y; o.crop_size = h.crop_size;
                for (int j = 0; j < 21; ++j) { o.lm[j][0] = h.lm[j].x; o.lm[j][1] = h.lm[j].y; }
                hand_ovl.push_back(o);
            }
            qgc_streamer->SendFrame(bgr_buf, cam_w, cam_h, cur_dets,
                                    cur_model_size, cur_inf_ms, hand_ovl, cur_hand_boxes);
        }

        frame_count++;

        // Periodic person-detected log (~5s interval at 30fps)
        if (frame_count % 150 == 0) {
            int persons = 0;
            for (const auto& d : cur_dets)
                if (d.class_id == 0 && d.confidence >= obs_cfg.conf_threshold) persons++;
            if (persons > 0)
                AI_LOG("PERSON x%d | steer=%.2f rad/s | speed=%.2f m/s | dist=%.2fm",
                       persons, pkt.angular_z, pkt.linear_x, pkt.nearest_distance);
        }
    }

    // ── Shutdown ──────────────────────────────────────────────────────
    if (infer_started && is.detector) {
        pthread_mutex_lock(&is.mtx);
        is.stop = true;
        pthread_cond_signal(&is.cond);
        pthread_mutex_unlock(&is.mtx);
        pthread_join(infer_tid, nullptr);
    } else if (load_tid) {
        // Model was still loading — wait for loader thread to exit cleanly
        pthread_join(load_tid, nullptr);
    }

    pthread_attr_destroy(&infer_attr);

    if (det_sock  >= 0) close(det_sock);
    if (pose_sock >= 0) close(pose_sock);
    if (hand_sock >= 0) close(hand_sock);

    // SHM cleanup: unmap only — name persists so consumer can remap on restart.
    rzv2h_shm::shm_producer_close(pose_shm_q);
    rzv2h_shm::shm_producer_close(hand_shm_q);

    if (rec_thread_running) {
        rec_ctx.stop.store(true);
        pthread_join(rec_tid, nullptr);
    }

    if (qgc_streamer) {
        qgc_streamer->Shutdown();
        delete qgc_streamer;
    }

    delete[] is.infer_buf;
    delete[] is.stage_buf;
    delete[] bgr_buf;
    delete[] zoom_buf;
    delete mctx.det;
    delete mctx.hand_det;
    camera.Release();
    AI_LOG("AI Camera Thread exiting (frames=%u)", frame_count);
    return nullptr;
}

} // namespace AI
