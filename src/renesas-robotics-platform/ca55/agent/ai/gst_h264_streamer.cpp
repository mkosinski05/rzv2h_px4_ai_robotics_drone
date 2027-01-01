/*
 * Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * gst_h264_streamer.cpp — GStreamer H.264 hardware-encoded stream to QGC
 *
 * Uses Renesas OMX encoder (omxh264enc / OMX.RENESAS.VIDEO.ENCODER.H264).
 * Input: BGR888 frames pushed via appsrc.
 * Output: RTP H.264 UDP stream on port 5600 (QGC default).
 *
 * Validated on RZ/V2H: ~1.2–1.5 Mbps actual at 2 Mbps target, 640×480@30fps,
 * ~14% CPU overhead (vs ~80% for software x264 + ~9 Mbps for JPEG/UDP).
 */
#include "gst_h264_streamer.h"
#include "draw_utils.h"
#include "lock_overlay.h"
#include "agent_target.h"
#include "runtime_config.h"
#include "agent_telemetry.h"

#include <gst/gst.h>
#include <gst/app/gstappsrc.h>
#include <gst/video/video.h>  // gst_video_event_new_downstream_force_key_unit

#include <sys/stat.h>
#include <sys/types.h>
#include <time.h>

#include <algorithm>
#include <cerrno>
#include <cinttypes>
#include <cstdio>
#include <cstring>
#include <chrono>
#include <sstream>
#include <thread>

#define H264_LOG(fmt, ...) fprintf(stderr, "[GST-H264] " fmt "\n", ##__VA_ARGS__)
#define H264_ERR(fmt, ...) fprintf(stderr, "[GST-H264 ERR] " fmt "\n", ##__VA_ARGS__)

namespace AI {

GstH264Streamer::GstH264Streamer() = default;

GstH264Streamer::~GstH264Streamer()
{
    Shutdown();
}

// Create the recording session directory: "<record_dir>/YYYYMMDD-HHMMSS/".
// Recursively creates parents. Returns empty string on failure (caller treats
// that as "recording disabled"). Each agent run gets a fresh subdir so
// segments from different sessions never overwrite each other.
static std::string prepare_record_dir(const std::string& root)
{
    if (root.empty()) return {};

    // Create the root if it doesn't exist (mkdir -p style).
    std::string path;
    path.reserve(root.size() + 32);
    for (size_t i = 0; i <= root.size(); ++i) {
        if (i == root.size() || root[i] == '/') {
            if (!path.empty() && path != "/") {
                if (mkdir(path.c_str(), 0755) != 0 && errno != EEXIST) {
                    H264_ERR("mkdir %s failed: %s", path.c_str(), strerror(errno));
                    return {};
                }
            }
            if (i < root.size()) path += '/';
        } else {
            path += root[i];
        }
    }

    char ts[32];
    time_t now = time(nullptr);
    struct tm tm_now;
    localtime_r(&now, &tm_now);
    strftime(ts, sizeof(ts), "%Y%m%d-%H%M%S", &tm_now);

    std::string session = path + "/" + ts;
    if (mkdir(session.c_str(), 0755) != 0 && errno != EEXIST) {
        H264_ERR("mkdir %s failed: %s", session.c_str(), strerror(errno));
        return {};
    }
    return session;
}

// Build "host1:port,host2:port,..." string for multiudpsink from a comma-separated
// IP list (e.g. "192.168.1.188,192.168.1.126") and a default port. If a token
// already contains ":<port>" it is used verbatim (per-host port override).
static std::string build_multiudp_clients(const std::string& ip_csv, uint16_t port)
{
    std::string result;
    std::istringstream ss(ip_csv);
    std::string token;
    while (std::getline(ss, token, ',')) {
        auto a = token.find_first_not_of(" \t");
        auto b = token.find_last_not_of(" \t");
        if (a == std::string::npos) continue;
        std::string host = token.substr(a, b - a + 1);
        if (!result.empty()) result += ',';
        if (host.find(':') != std::string::npos) {
            // Token already specifies a port — use as-is.
            result += host;
        } else {
            result += host + ':' + std::to_string(port);
        }
    }
    return result;
}

bool GstH264Streamer::Init(const Config& cfg, int frame_w, int frame_h)
{
    if (cfg.dest_ip.empty()) {
        H264_ERR("dest_ip is empty — set QGC host IP");
        return false;
    }

    cfg_     = cfg;
    frame_w_ = frame_w;
    frame_h_ = frame_h;

    // Surface the overlay toggles once at startup (env-init; runtime-mutable later).
    {
        const AI::RuntimeFlags rt = AI::RuntimeConfig::instance().get();
        H264_LOG("overlay toggles: draw_pose=%d draw_hand=%d box=%s person_conf_min=%.2f",
                 (int)rt.draw_pose, (int)rt.draw_hand, rt.box_corner ? "corner" : "full",
                 rt.person_conf_min);
    }

    draw_buf_ = new (std::nothrow) uint8_t[(size_t)frame_w * frame_h * 3];
    if (!draw_buf_) {
        H264_ERR("Failed to allocate draw buffer (%dx%d BGR)", frame_w, frame_h);
        return false;
    }

    // Safe to call multiple times — GStreamer ignores if already initialised
    gst_init(nullptr, nullptr);

    // Pipeline: appsrc (BGR) → videoconvert → I420 → encoder → RTP → UDP
    // H.264 uses software x264enc (ultrafast/zerolatency). The Renesas OMX H.264
    // encoder (omxh264enc) produces magenta/green vertical bands on RZ/V2H, even
    // with clean BGR input; see docs/ros2_application/GSTREAMER_H264_COLOR_ARTIFACT.md.
    // H.265 still uses omxh265enc (QGC_CODEC=h265).
    // x264enc takes bitrate in kbit/s; key-int-max is the keyframe interval in frames.
    // do-timestamp=true: appsrc stamps each buffer with the pipeline running-time at
    //   push time — no manual PTS calculation, no possible clock-offset accumulation.
    // max-size-time=0 max-size-bytes=0: disable time/byte limits on queues; only
    //   the buffer count limit (1 or 2) applies, preventing silent time-based buffering.
    // leaky=2 (downstream): drop oldest frame when queue is full to bound end-to-end latency.
    // periodicity-idr=15: IDR every ~0.5s so QGC syncs quickly on stream join.
    // multiudpsink sends one encoded stream to multiple destinations simultaneously.
    // clients= accepts "host1:port,host2:port,..." for zero-cost fan-out.
    std::string clients = build_multiudp_clients(cfg.dest_ip, cfg.dest_port);

    // H.265 (HEVC) uses omxh265enc/h265parse/rtph265pay — same OMX HW, ~50% less bandwidth
    // than H.264 at equal visual quality. Enable via QGC_CODEC=h265 env var.
    // VBR (variable bitrate) distributes bits more efficiently than CBR: static scenes use
    // fewer bits, motion peaks use more, average bitrate stays at target.
    // H.264 deliberately avoids omxh264enc (purple/green band artifact, see note above).
    char enc_str[256];
    if (cfg.use_h265) {
        snprintf(enc_str, sizeof(enc_str),
            "omxh265enc target-bitrate=%d control-rate=variable b-frames=0 periodicity-idr=%d",
            cfg.bitrate, cfg.idr_interval);
    } else {
        snprintf(enc_str, sizeof(enc_str),
            "x264enc bitrate=%d speed-preset=ultrafast tune=zerolatency bframes=0 key-int-max=%d",
            cfg.bitrate / 1000, cfg.idr_interval);
    }
    const char* parse_elem= cfg.use_h265 ? "h265parse"  : "h264parse";
    const char* pay_elem  = cfg.use_h265 ? "rtph265pay" : "rtph264pay";

    // Optional recording branch: tee the parsed encoded stream into splitmuxsink
    // so the same encoder feeds both the network stream and the local file.
    // No extra encode CPU. File contains the exact bitstream QGC receives.
    // splitmuxsink uses mp4mux (default) which supports both H.264 and H.265.
    // max-size-time is in nanoseconds. max-files=0 means "keep all segments".
    std::string record_session = prepare_record_dir(cfg.record_dir);
    record_session_dir_ = record_session;

    // Recording branch uses a `valve` element so that gating is a single
    // boolean toggle ("drop") at runtime — no pipeline restart, no impact on
    // the QGC streaming branch. valve starts dropping; SetRecording(true)
    // opens it on the first arm event.
    std::string tee_and_record;
    if (!record_session.empty()) {
        std::string location = record_session + "/seg-%05d.mp4";
        char rec_buf[640];
        snprintf(rec_buf, sizeof(rec_buf),
            "! tee name=enc_t "
            "enc_t. ! queue max-size-buffers=64 max-size-time=0 max-size-bytes=0 leaky=0 "
                  "! valve name=rec_valve drop=true "
                  "! splitmuxsink name=rec_sink location=\"%s\" "
                  "max-size-time=%lld max-files=%d async-finalize=true "
            "enc_t. ! queue max-size-buffers=2 max-size-time=0 max-size-bytes=0 leaky=2 ",
            location.c_str(),
            (long long)cfg.record_segment_s * 1000000000LL,
            cfg.record_max_files);
        tee_and_record = rec_buf;
    } else {
        // No recording: keep the queue that buffers between parser and payloader.
        tee_and_record =
            "! queue max-size-buffers=2 max-size-time=0 max-size-bytes=0 leaky=2 ";
    }

    char pipeline_str[2048];
    snprintf(pipeline_str, sizeof(pipeline_str),
        "appsrc name=src format=time is-live=true block=false do-timestamp=true "
        "! video/x-raw,format=BGR,width=%d,height=%d,framerate=%d/1 "
        "! videoconvert "
        "! video/x-raw,format=I420 "
        "! queue max-size-buffers=2 max-size-time=0 max-size-bytes=0 leaky=2 "
        "! %s "
        "! %s config-interval=-1 "
        "%s"
        "! %s config-interval=-1 pt=96 perfect-rtptime=false "
        "! multiudpsink clients=%s sync=false async=false",
        frame_w, frame_h, cfg.fps,
        enc_str,
        parse_elem,
        tee_and_record.c_str(),
        pay_elem,
        clients.c_str());

    H264_LOG("Pipeline: %s", pipeline_str);
    if (!record_session.empty()) {
        H264_LOG("Recording to %s/seg-%%05d.mp4  segment=%ds  max-files=%d",
                 record_session.c_str(), cfg.record_segment_s, cfg.record_max_files);
    }

    GError* err = nullptr;
    pipeline_ = gst_parse_launch(pipeline_str, &err);
    if (!pipeline_ || err) {
        H264_ERR("gst_parse_launch failed: %s", err ? err->message : "unknown error");
        if (err) g_error_free(err);
        delete[] draw_buf_; draw_buf_ = nullptr;
        return false;
    }

    appsrc_ = gst_bin_get_by_name(GST_BIN(pipeline_), "src");
    if (!appsrc_) {
        H264_ERR("Could not find appsrc element in pipeline");
        gst_object_unref(pipeline_); pipeline_ = nullptr;
        delete[] draw_buf_; draw_buf_ = nullptr;
        return false;
    }

    // Resolve recording-branch handles when the recording branch is present.
    // gst_bin_get_by_name returns nullptr cleanly if the element doesn't exist
    // (no-recording pipeline) — that's expected and not an error.
    record_valve_ = gst_bin_get_by_name(GST_BIN(pipeline_), "rec_valve");
    split_sink_   = gst_bin_get_by_name(GST_BIN(pipeline_), "rec_sink");

    g_object_set(appsrc_,
        "stream-type", 0,          // GST_APP_STREAM_TYPE_STREAM
        "format",      GST_FORMAT_TIME,
        "is-live",     TRUE,
        nullptr);

    GstStateChangeReturn ret = gst_element_set_state(pipeline_, GST_STATE_PLAYING);
    if (ret == GST_STATE_CHANGE_FAILURE) {
        H264_ERR("Failed to set pipeline to PLAYING — check omxh264enc / OMX libs");
        gst_object_unref(appsrc_);  appsrc_   = nullptr;
        gst_object_unref(pipeline_); pipeline_ = nullptr;
        delete[] draw_buf_; draw_buf_ = nullptr;
        return false;
    }

    H264_LOG("%s QGC stream ready → [%s]  %d kbps  %dfps",
            cfg.use_h265 ? "H.265" : "H.264",
            clients.c_str(), cfg.bitrate / 1000, cfg.fps);
    return true;
}

void GstH264Streamer::Shutdown()
{
    if (pipeline_) {
        // Send EOS so encoder flushes its last frames before we stop
        gst_element_send_event(pipeline_, gst_event_new_eos());
        GstBus* bus = gst_element_get_bus(pipeline_);
        if (bus) {
            // Wait up to 500 ms for EOS or error
            gst_bus_timed_pop_filtered(bus, 500 * GST_MSECOND,
                (GstMessageType)(GST_MESSAGE_EOS | GST_MESSAGE_ERROR));
            gst_object_unref(bus);
        }
        gst_element_set_state(pipeline_, GST_STATE_NULL);
    }
    if (record_valve_) {
        gst_object_unref(record_valve_);
        record_valve_ = nullptr;
    }
    if (split_sink_) {
        gst_object_unref(split_sink_);
        split_sink_ = nullptr;
    }
    if (appsrc_) {
        gst_object_unref(appsrc_);
        appsrc_ = nullptr;
    }
    if (pipeline_) {
        gst_object_unref(pipeline_);
        pipeline_ = nullptr;
    }
    if (draw_buf_) {
        delete[] draw_buf_;
        draw_buf_ = nullptr;
    }
    H264_LOG("Shutdown — sent %" PRIu64 " frames", frame_id_);
}

void GstH264Streamer::SetRecording(bool enable)
{
    // Recording branch absent (no record_dir at Init time) → nothing to gate.
    if (!record_valve_ || !split_sink_) {
        return;
    }
    if (enable == recording_) {
        return;  // idempotent — no state change
    }
    recording_ = enable;

    if (enable) {
        // Open the valve. splitmuxsink will start a new file on the next IDR
        // it sees (the encoder is configured with a short IDR interval so the
        // wait is bounded — typically <0.5s after open).
        g_object_set(record_valve_, "drop", FALSE, nullptr);
        H264_LOG("Recording: ENABLED");
    } else {
        // Finalize the current MP4 before blocking the valve. The previous
        // implementation emitted "split-now" then immediately set drop=TRUE,
        // which starved splitmuxsink of the next keyframe it needed to
        // actually close the fragment — the trailing file ended up truncated
        // / unplayable.
        //
        // Fix:
        //  1. Request an immediate IDR from the encoder via an UPSTREAM
        //     force-key-unit event sent on the splitmuxsink's video sink
        //     pad. Upstream FKU is the "please give me a keyframe" event
        //     that travels back to the encoder (downstream FKU is the
        //     opposite — it announces a keyframe is coming, which is not
        //     what we want here). omxh*enc honors upstream FKU and emits
        //     an IDR on the next encode tick.
        //  2. Tell splitmuxsink to split at that keyframe.
        //  3. Wait briefly for the keyframe to flow through encoder →
        //     parser → valve → splitmuxsink and finalize the segment.
        //  4. Only THEN close the valve.
        //
        // The wait is bounded: force-key-unit takes effect on the very next
        // encode cycle (~1 frame at 30 fps), so 250 ms is comfortable headroom
        // even for HW encoders with a small queue. async-finalize=true means
        // the actual mp4 mux finalization can finish slightly after we close
        // the valve — that's fine, splitmuxsink retains its own ref on the
        // fragment file until the moov atom is written.
        GstPad* sinkpad = gst_element_get_static_pad(split_sink_, "video");
        if (sinkpad) {
            GstEvent* fku = gst_video_event_new_upstream_force_key_unit(
                GST_CLOCK_TIME_NONE,  // running-time: ASAP
                TRUE,                 // all-headers (SPS/PPS in front of IDR)
                0);                   // count
            gst_pad_send_event(sinkpad, fku);
            gst_object_unref(sinkpad);
        }
        g_signal_emit_by_name(split_sink_, "split-now");
        // Give splitmuxsink time to see the forced IDR and close the fragment.
        // Called from the rec_listener thread (ai_thread.cpp), so blocking
        // briefly is acceptable.
        std::this_thread::sleep_for(std::chrono::milliseconds(250));
        g_object_set(record_valve_, "drop", TRUE, nullptr);
        H264_LOG("Recording: DISABLED (current segment finalized)");
    }
}

bool GstH264Streamer::SendFrame(const uint8_t* bgr_buf, int width, int height,
                                 const std::vector<Detection>& dets,
                                 int model_size, float inference_ms,
                                 const std::vector<HandOverlay>& hands,
                                 const std::vector<HandBoxOverlay>& hand_boxes)
{
    if (!pipeline_ || !appsrc_ || !draw_buf_) return false;

    const AI::RuntimeFlags rt = AI::RuntimeConfig::instance().get();

    // Static STREAM_FPS_DIV count-skip (env).
    frame_counter_++;
    if (cfg_.skip_frames > 1 && (frame_counter_ % cfg_.skip_frames != 0))
        return false;
    // Runtime video_fps (B4): credit-accumulator throttle. Each frame adds dt*video_fps credits;
    // emit when >=1 credit. This hits the target rate accurately regardless of the actual input
    // rate (e.g. 10 fps out of a 15 fps camera = keep 2 of every 3), and caps at the input rate.
    // Camera keeps capturing; we just drop frames before encode/send (no V4L2/GStreamer reneg).
    if (rt.video_fps > 0) {
        static double credit = 0.0;
        static std::chrono::steady_clock::time_point last{};
        const auto now_t = std::chrono::steady_clock::now();
        if (last.time_since_epoch().count() != 0)
            credit += std::chrono::duration<double>(now_t - last).count() * (double)rt.video_fps;
        last = now_t;
        if (credit < 1.0) return false;   // not enough budget → drop this frame
        credit -= 1.0;
        if (credit > 2.0) credit = 2.0;   // cap burst after a gap
    }

    const size_t frame_bytes = (size_t)width * height * 3;

    // Draw bounding boxes and pose skeleton onto a copy of the frame.
    // Locked target: draw_detections_mapped replaces its red box with cyan;
    // draw_lock_overlay adds the "LOCK #id" label on top.
    // Overlay toggles (rt fetched at the top of SendFrame; default pose OFF, hand ON, box=corners).
    memcpy(draw_buf_, bgr_buf, frame_bytes);

    // ── Manual lock from QGC (B2): click → lock a person/hand, drawn GREEN, tracked across frames.
    // Single-threaded (main loop) → function-local persistent state is safe.
    static bool     ml_active = false, ml_hand = false;
    static float    mlx1 = 0, mly1 = 0, mlx2 = 0, mly2 = 0;  // locked person bbox (camera px)
    static uint32_t ml_id = 0;
    const float sx = (float)width / (float)model_size;
    const float sy = (float)height / (float)model_size;
    auto det_box = [&](const Detection& d, float& X1, float& Y1, float& X2, float& Y2) {
        X1 = d.bbox.x1 * sx; Y1 = d.bbox.y1 * sy; X2 = d.bbox.x2 * sx; Y2 = d.bbox.y2 * sy;
    };

    // Clear the manual lock whenever the view flips: a person lock is meaningless in Hand view and a
    // hand lock in Person view, so switching Person<->Hand starts unlocked (matches QGC expectation).
    auto clear_hand_sel = []() {
        AI::RuntimeConfig::instance().update([](AI::RuntimeFlags& f) { f.hand_sel_active = false; });
    };
    static int ml_last_view = -1;
    if (rt.view_mode != ml_last_view) { ml_active = false; clear_hand_sel(); ml_last_view = rt.view_mode; }

    // Atomically read+clear the one-shot lock command. Acting on the consumed values (not the
    // top-of-frame `rt` snapshot) keeps the click coherent and never clobbers a concurrent
    // config update from the UDP control thread (it no longer writes the whole struct back).
    float lock_x = 0.0f, lock_y = 0.0f; bool lock_hand = false;
    const int lock_cmd = AI::RuntimeConfig::instance().consume_lock_cmd(lock_x, lock_y, lock_hand);
    if (lock_cmd != 0) {
        if (lock_cmd == 2) {                          // unlock
            ml_active = false;
            clear_hand_sel();
        } else if (lock_hand) {                       // lock a hand (yolox box) → follow via hand_sel
            // lock_x < 0 is the "best hand" sentinel (lock:{type:hand,best:true}, e.g. the
            // qgc_track_bridge RC-arm auto-lock): pick the highest-score box. Otherwise resolve the
            // click point against the boxes. A click/best that finds no hand keeps the current lock
            // (only `unlock` clears it).
            const AI::HandBoxOverlay* pick = nullptr;
            if (lock_x < 0.0f) {
                for (const auto& b : hand_boxes) {
                    if (!pick || b.score > pick->score) pick = &b;
                }
            } else {
                const float px = lock_x * (float)width, py = lock_y * (float)height;
                for (const auto& b : hand_boxes) {
                    if (px >= b.x1 && px <= b.x2 && py >= b.y1 && py <= b.y2) { pick = &b; break; }
                }
            }
            if (pick) {
                mlx1 = pick->x1; mly1 = pick->y1; mlx2 = pick->x2; mly2 = pick->y2;
                ml_active = true; ml_hand = true; ++ml_id;
                const float cx = 0.5f * (pick->x1 + pick->x2), cy = 0.5f * (pick->y1 + pick->y2);
                AI::RuntimeConfig::instance().update([&](AI::RuntimeFlags& f) {
                    f.hand_sel_active = true; f.hand_sel_x = cx; f.hand_sel_y = cy; });
            }
        } else {                                      // lock the person under the click
            const float px = lock_x * (float)width, py = lock_y * (float)height;
            // Click that hits no person keeps the current lock (only `unlock` clears it).
            for (const auto& d : dets) {
                if (d.class_id != 0) continue;
                float X1, Y1, X2, Y2; det_box(d, X1, Y1, X2, Y2);
                if (px >= X1 && px <= X2 && py >= Y1 && py <= Y2) {
                    mlx1 = X1; mly1 = Y1; mlx2 = X2; mly2 = Y2;
                    ml_active = true; ml_hand = false; ++ml_id;
                    break;
                }
            }
        }
    }
    // Track the locked person: snap the box to the best-IoU detection each frame (keep last if lost).
    if (ml_active && !ml_hand) {
        float best_iou = 0.0f; const Detection* best = nullptr;
        for (const auto& d : dets) {
            if (d.class_id != 0) continue;
            float X1, Y1, X2, Y2; det_box(d, X1, Y1, X2, Y2);
            const float ix1 = std::max(mlx1, X1), iy1 = std::max(mly1, Y1);
            const float ix2 = std::min(mlx2, X2), iy2 = std::min(mly2, Y2);
            if (ix1 < ix2 && iy1 < iy2) {
                const float inter = (ix2 - ix1) * (iy2 - iy1);
                const float uni = (mlx2 - mlx1) * (mly2 - mly1) + (X2 - X1) * (Y2 - Y1) - inter;
                const float iou = uni > 0.0f ? inter / uni : 0.0f;
                if (iou > best_iou) { best_iou = iou; best = &d; }
            }
        }
        if (best && best_iou > 0.3f) det_box(*best, mlx1, mly1, mlx2, mly2);
    }

    // View mode (QGC): PERSON draws person boxes + pose skeleton; HAND draws hand boxes + skeletons.
    // Normal Flight (demo_mode=normal) draws NO overlay — video only.
    const bool normal = (rt.demo_mode == AI::DEMO_NORMAL);
    const bool person_view = (rt.view_mode == AI::VIEW_PERSON);
    AI::LockHint hint;   // inactive unless something is locked (also drives active_track publish)
    if (!normal) {
        if (ml_active && !ml_hand) {
            hint = { true, ml_id, mlx1, mly1, mlx2, mly2 };  // QGC manual lock takes precedence
        } else {
            AI::LockSnapshot ls = AI::LockOverlay::instance().get();
            if (ls.locked) hint = { true, ls.id, ls.x1, ls.y1, ls.x2, ls.y2 };
        }
        if (person_view)
            draw_detections_mapped(draw_buf_, width, height, dets, model_size, hint,
                                   rt.box_corner, rt.person_conf_min);
        // PERSON view: pose skeleton (box already drawn above), toggled by draw_skeleton.
        if (person_view && rt.draw_skeleton)
            draw_pose_skeleton_mapped(draw_buf_, width, height, dets, model_size);
        // HAND view: one box per hand (followed=green, others magenta); skeletons drawn box-less on
        // top (multiple when draw_skeleton is on and several hands are processed).
        if (!person_view) {
            // HAND_BOX_SHRINK (env, default 0.85): shrink drawn boxes toward centre so they hug the
            // hand (the raw yolox box runs a little loose). Tunable without a rebuild.
            static const float box_shrink = []() {
                const char* s = getenv("HAND_BOX_SHRINK");
                float v = (s && *s) ? (float)atof(s) : 1.0f;   // processed hand already snug (landmark bbox)
                return (v > 0.3f && v <= 1.0f) ? v : 1.0f;
            }();
            // Locked → show ONLY the locked hand's box (others hidden); unlocked → all candidates.
            draw_hand_boxes_mapped(draw_buf_, width, height, hand_boxes, rt.box_corner, box_shrink,
                                   /*only_selected=*/rt.hand_sel_active);
            draw_hand_skeleton_mapped(draw_buf_, width, height, hands, rt.box_corner,
                                      /*locked=*/(ml_active && ml_hand),
                                      /*draw_skel=*/rt.draw_skeleton, /*draw_box=*/false);
        }
    }

    // B5 active_track: publish the locked person (normalized bbox) for the active-track bridge.
    // Runs every frame (even in Normal) so leaving active_track emits the unlock and the follower
    // stops chasing a ghost. In Normal/non-active modes at_mode=false → publish_state sends unlock.
    {
        const bool at_mode = (rt.demo_mode == AI::DEMO_ACTIVE_TRACK);
        const float iw = width > 0 ? (float)width : 1.0f, ih = height > 0 ? (float)height : 1.0f;
        AI::AgentTarget::instance().publish_state(at_mode, hint.active, hint.id,
                                                  hint.x1 / iw, hint.y1 / ih,
                                                  hint.x2 / iw, hint.y2 / ih);
    }

    // Telemetry (→ QGC): overlay/encode rate (frames actually drawn+encoded) + target bitrate.
    {
        static auto   fps_t0 = std::chrono::steady_clock::now();
        static uint32_t fps_n = 0;
        ++fps_n;
        const auto   now_t = std::chrono::steady_clock::now();
        const double el    = std::chrono::duration<double>(now_t - fps_t0).count();
        if (el >= 1.0) {
            const float fps = (float)(fps_n / el);
            AI::Telemetry::instance().set_overlay_fps(fps);
            AI::Telemetry::instance().set_stream(fps, (float)cfg_.bitrate / 1000.0f);
            fps_n  = 0;
            fps_t0 = now_t;
        }
    }

    // Stats overlay (top-left): "AI:59MS 2DET"
    // Shows DRP-AI inference latency and detection count (stream always runs at camera FPS)
    char overlay[64];
    snprintf(overlay, sizeof(overlay), "AI:%dMS %dDET",
             (int)inference_ms, (int)dets.size());
    int ow = (int)strlen(overlay) * 6 + 4;
    for (int y = 2; y < 12; ++y)
        for (int x = 2; x < ow + 2 && x < width; ++x)
            draw_pixel(draw_buf_, width, height, x, y, 0, 0, 0);
    draw_text(draw_buf_, width, height, 4, 3, overlay, 0, 255, 0);

    // Wrap frame data in a GstBuffer (zero-copy not possible without DMA buf)
    GstBuffer* buf = gst_buffer_new_allocate(nullptr, frame_bytes, nullptr);
    if (!buf) return false;

    GstMapInfo map;
    if (!gst_buffer_map(buf, &map, GST_MAP_WRITE)) {
        gst_buffer_unref(buf);
        return false;
    }
    memcpy(map.data, draw_buf_, frame_bytes);
    gst_buffer_unmap(buf, &map);

    // PTS is assigned by appsrc do-timestamp=true at push time (pipeline running_time).
    // This guarantees zero offset between PTS and pipeline clock — no accumulation possible.
    // Hint DURATION so downstream elements know the nominal frame interval.
    GST_BUFFER_DURATION(buf) = GST_SECOND / (guint64)cfg_.fps;

    GstFlowReturn flow = gst_app_src_push_buffer(GST_APP_SRC(appsrc_), buf);
    // buf is now owned by GStreamer regardless of return value
    if (flow != GST_FLOW_OK) {
        // Downstream error (encoder stalled, network error, etc.) — not fatal
        H264_ERR("gst_app_src_push_buffer returned %d", (int)flow);
        return false;
    }

    frame_id_++;
    return true;
}

} // namespace AI
