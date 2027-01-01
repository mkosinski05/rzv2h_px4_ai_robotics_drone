/*
 * Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef AI_GST_H264_STREAMER_H
#define AI_GST_H264_STREAMER_H

/**
 * GStreamer H.264 hardware-encoded stream to QGC (UDP RTP, port 5600).
 * H.264 uses software x264enc (the Renesas OMX H.264 encoder produces
 * magenta/green bands; see docs/ros2_application/GSTREAMER_H264_COLOR_ARTIFACT.md).
 * H.265 uses the Renesas OMX HEVC encoder (omxh265enc).
 *
 * Pipeline (H.264):
 *   appsrc (BGR) → videoconvert → I420 → x264enc → rtph264pay → udpsink
 *
 * QGC setup: Application Settings → Video → Source: UDP H.264, Port: 5600
 *
 * SendFrame() mirrors UdpImageStreamer's interface but adds an optional trailing
 * `hands` overlay arg (defaulted), so existing callers stay source-compatible.
 */

#include "obstacle_processor.h"
#include "hand_overlay.h"
#include <cstdint>
#include <string>
#include <vector>

// Forward-declare GStreamer types to keep GStreamer headers out of this header
typedef struct _GstElement GstElement;

namespace AI {

class GstH264Streamer {
public:
    struct Config {
        std::string dest_ip;              // QGC host IP(s), comma-separated (required)
        uint16_t    dest_port  = 5600;    // QGC UDP video port
        int         bitrate    = 4000000; // bits/s target bitrate (4 Mbps default)
        int         fps        = 30;
        int         skip_frames = 1;      // stream every Nth frame (1 = no skip)
        bool        use_h265   = false;   // true = omxh265enc/rtph265pay (HEVC, ~50% less BW)
        int         idr_interval = 5;    // IDR (keyframe) every N frames; shorter = faster QGC recovery after packet loss

        // Local recording branch (tee from the same encoder feeding QGC). Empty
        // record_dir disables recording entirely.
        //   record_dir         — directory to write MP4 fragments into. Created
        //                        on Init() if missing. A timestamped subdir is
        //                        appended ("YYYYMMDD-HHMMSS/") to keep runs
        //                        separate across reboots.
        //   record_segment_s   — split MP4 file at this duration (seconds).
        //                        Fragmented files survive an unclean shutdown.
        //   record_max_files   — splitmuxsink "max-files" knob: when set > 0,
        //                        oldest segments are deleted as new ones land,
        //                        so the recording loops within bounded storage.
        std::string record_dir;
        int         record_segment_s = 60;
        int         record_max_files = 0;
    };

    GstH264Streamer();
    ~GstH264Streamer();

    bool Init(const Config& cfg, int frame_w, int frame_h);
    void Shutdown();

    /**
     * Draw bboxes on a copy of bgr_buf, H.264-encode, send via RTP/UDP.
     * Returns true if frame was pushed to encoder, false if skipped or error.
     */
    bool SendFrame(const uint8_t* bgr_buf, int width, int height,
                   const std::vector<Detection>& dets,
                   int model_size, float inference_ms,
                   const std::vector<HandOverlay>& hands = {},
                   const std::vector<HandBoxOverlay>& hand_boxes = {});

    /**
     * Toggle local recording on/off. Idempotent.
     *   enable=true  → unblock the valve in front of splitmuxsink so the next
     *                  IDR frame opens a new MP4 segment.
     *   enable=false → signal splitmuxsink to finalize the current file, then
     *                  re-block the valve so subsequent frames are dropped.
     * No-op when Config::record_dir is empty (recording disabled at Init).
     * Thread-safe — safe to call from any thread; uses GStreamer's internal locks.
     */
    void SetRecording(bool enable);

    /** True if recording is currently active (valve open). */
    bool IsRecording() const { return recording_; }

private:
    GstElement* pipeline_     = nullptr;
    GstElement* appsrc_       = nullptr;
    GstElement* record_valve_ = nullptr;  // ref-counted handle to the valve
    GstElement* split_sink_   = nullptr;  // ref-counted handle to splitmuxsink

    Config      cfg_;
    int         frame_w_      = 0;
    int         frame_h_      = 0;
    uint64_t    frame_id_     = 0;
    uint32_t    frame_counter_= 0;

    uint8_t*    draw_buf_     = nullptr;  // scratch buffer for bbox drawing
    std::string record_session_dir_;      // resolved session dir for log readback
    bool        recording_    = false;    // last SetRecording() state
};

} // namespace AI

#endif // AI_GST_H264_STREAMER_H
