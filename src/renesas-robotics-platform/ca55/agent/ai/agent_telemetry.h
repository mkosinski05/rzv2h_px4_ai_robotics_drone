/*
 * Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file agent_telemetry.h
 * @brief Process-wide performance/health snapshot, published to the custom QGC.
 *
 * Producers (AI thread, streamer) push their metrics here; the control socket's telemetry
 * thread reads a snapshot ~1-2 Hz and sends it as JSON UDP to QGC. Thread-safe singleton,
 * mirrors RuntimeConfig. All fields optional/best-effort.
 */
#ifndef AI_AGENT_TELEMETRY_H
#define AI_AGENT_TELEMETRY_H

#include <mutex>

namespace AI {

struct TelemetrySnapshot {
    float cpu_ca55     = 0.0f;  // aggregate CA55 CPU load %
    float infer_pose_ms = 0.0f; // last YOLO-pose DRP-AI inference ms
    float infer_hand_ms = 0.0f; // last hand-landmark DRP-AI inference ms (0 if hand model off)
    float overlay_fps   = 0.0f; // overlay/draw rate (frames pushed to encoder per s)
    float encode_fps    = 0.0f; // encoder feed rate (≈ overlay_fps after skip)
    float stream_kbps   = 0.0f; // configured/target H.264/H.265 bitrate (kbps)
    float packet_loss   = 0.0f; // RTP loss % (0 until RTCP feedback wired)
};

class Telemetry {
public:
    static Telemetry& instance() { static Telemetry t; return t; }

    void set_infer(float pose_ms, float hand_ms)
    {
        std::lock_guard<std::mutex> lk(mu_);
        s_.infer_pose_ms = pose_ms;
        s_.infer_hand_ms = hand_ms;
    }
    void set_overlay_fps(float f) { std::lock_guard<std::mutex> lk(mu_); s_.overlay_fps = f; }
    void set_stream(float encode_fps, float kbps)
    {
        std::lock_guard<std::mutex> lk(mu_);
        s_.encode_fps  = encode_fps;
        s_.stream_kbps = kbps;
    }
    void set_cpu(float c) { std::lock_guard<std::mutex> lk(mu_); s_.cpu_ca55 = c; }

    TelemetrySnapshot get() const { std::lock_guard<std::mutex> lk(mu_); return s_; }

private:
    mutable std::mutex mu_;
    TelemetrySnapshot  s_;
};

} // namespace AI

#endif // AI_AGENT_TELEMETRY_H
