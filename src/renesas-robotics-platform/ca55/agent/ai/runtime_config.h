/*
 * Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file runtime_config.h
 * @brief Process-wide, thread-safe overlay/runtime configuration.
 *
 * A single shared snapshot of overlay toggles read by the streamer each frame.
 * Initialised from environment variables on first access; later phases mutate it
 * at runtime via a UDP control socket (custom QGC / app) — no service restart.
 *
 * Mirrors the LockOverlay::instance() singleton pattern already used in the draw path.
 */
#ifndef AI_RUNTIME_CONFIG_H
#define AI_RUNTIME_CONFIG_H

#include <mutex>
#include <cstdlib>
#include <cmath>

namespace AI {

enum DemoMode { DEMO_NORMAL = 0, DEMO_HAND_TILT = 1, DEMO_ACTIVE_TRACK = 2 };

// View mode (QGC switch) — two mutually-exclusive pipelines:
//   PERSON = yolov8-pose only (person boxes + optional pose skeleton); no hand pipeline.
//   HAND   = yolox_hand → hand_landmark (hand box + optional hand skeleton); no pose.
//            (Falls back to the pose-wrist hand ROI when HAND_MODEL_YOLOX is not loaded.)
enum ViewMode { VIEW_PERSON = 0, VIEW_HAND = 1 };

struct RuntimeFlags {
    bool  draw_pose       = false; // DRAW_POSE — person pose skeleton overlay (default OFF per product req)
    bool  draw_hand       = true;  // DRAW_HAND — hand 21-keypoint overlay (control input → default ON)
    bool  box_corner      = true;  // BOX_STYLE — person box as 4 DJI-style corner marks (default); "full"=rect
    float person_conf_min = 0.5f;  // PERSON_CONF_MIN / explicit QGC conf_min override
    bool  conf_min_overridden = false; // true after QGC explicitly sets conf_min at runtime
    // One-shot lock command from QGC (consumed + cleared by the streamer after it resolves the
    // click against the current detections). 0=none, 1=lock, 2=unlock.
    int   lock_cmd  = 0;
    float lock_x    = 0.0f;   // normalized click point [0,1] within the video frame
    float lock_y    = 0.0f;
    bool  lock_hand = false;  // true = lock a hand, false = lock a person
    int   video_fps  = 0;     // VIDEO_FPS — target stream fps (0 = full camera fps; else frame-skip)
    float video_zoom = 1.0f;  // VIDEO_ZOOM — digital center-crop zoom [1.0..4.0] (C270 has no optics)
    int   demo_mode  = DEMO_NORMAL;  // DEMO_MODE — normal / hand_tilt / active_track behaviour
    int   view_mode  = VIEW_PERSON;  // VIEW_MODE — person (pose) vs hand (yolox→landmark)
    bool  draw_skeleton = false;     // DRAW_SKELETON — draw the active mode's skeleton overlay
                                     // (default OFF to match the QGC checkbox's default state)
    // Selected-hand target (HAND view): the streamer resolves a click against the yolox hand boxes
    // and writes the chosen box centre here; the inference worker runs hand_landmark on / follows the
    // box nearest this point. Persists until unlock / view switch clears it (hand_sel_active=false).
    bool  hand_sel_active = false;
    float hand_sel_x = 0.0f;         // camera pixels
    float hand_sel_y = 0.0f;
    // HAND_AWAIT (RC-only hand-tilt demo): "wait for a best hand" session. Set by qgc_track_bridge
    // while the vehicle is armed + OFFBOARD in the hand-tilt demo. While true, the inference worker
    // auto-locks the highest-score hand as soon as one appears — this acquires on arm AND RE-acquires
    // the best remaining hand the instant the previous lock is lost (no delay), so control is never
    // permanently lost. Cleared by the bridge on disarm / kill / leaving OFFBOARD, and reset here on
    // any demo-mode switch. Default false (no auto-lock outside the RC hand demo).
    bool  hand_await = false;
    // FORCE_OFFBOARD (custom-QGC bench-safety toggle): true = permitted to force-arm + OFFBOARD on
    // the props-off headball bench (bypassing the manual-mode+throttle ritual); false = stock
    // upstream arming (GPS/EKF/preflight, no arm -f, no skipped checks). Heartbeat-gated by the
    // control socket: QGC refreshes it ~2 Hz and it is auto-revoked to false if that heartbeat goes
    // stale (>2 s), so a dropped link can never leave the bypass latched on. Default false = safe.
    // QGC is the source of truth — it is NOT bootstrapped from env and NOT echoed back in telemetry.
    bool  force_offboard = false;
};

class RuntimeConfig {
public:
    static RuntimeConfig& instance()
    {
        static RuntimeConfig s;   // Meyers singleton: env-loaded once on first access
        return s;
    }

    // Atomic snapshot for the per-frame draw path.
    RuntimeFlags get() const
    {
        std::lock_guard<std::mutex> lk(mu_);
        return flags_;
    }

    // Replace the whole config (env bootstrap / tests only — NOT for partial updates).
    void set(const RuntimeFlags& f)
    {
        std::lock_guard<std::mutex> lk(mu_);
        flags_ = f;
    }

    // Apply a partial mutation under the lock. Use this for any read-modify-write so a
    // concurrent writer's fields are never clobbered by a stale whole-struct write-back.
    // `fn` runs while the mutex is held → keep it short and non-blocking.
    template <class Fn>
    void update(Fn&& fn)
    {
        std::lock_guard<std::mutex> lk(mu_);
        fn(flags_);
    }

    // Atomically read + clear the one-shot lock command (consumed by the streamer each frame).
    // Returns the command (0=none, 1=lock, 2=unlock) and copies out the associated click params
    // captured at the SAME instant as the clear, so the streamer acts on coherent values and a
    // concurrently-arriving new command is never lost.
    int consume_lock_cmd(float& x, float& y, bool& hand)
    {
        std::lock_guard<std::mutex> lk(mu_);
        const int cmd = flags_.lock_cmd;
        x = flags_.lock_x; y = flags_.lock_y; hand = flags_.lock_hand;
        flags_.lock_cmd = 0;
        return cmd;
    }

private:
    RuntimeConfig() { load_env(); }

    void load_env()
    {
        flags_.draw_pose       = env_bool("DRAW_POSE", flags_.draw_pose);
        flags_.draw_hand       = env_bool("DRAW_HAND", flags_.draw_hand);
        flags_.box_corner      = env_box_corner("BOX_STYLE", flags_.box_corner);
        flags_.person_conf_min = env_float("PERSON_CONF_MIN", flags_.person_conf_min, 0.0f, 1.0f);
        flags_.view_mode       = env_view_mode("VIEW_MODE", flags_.view_mode);
        flags_.draw_skeleton   = env_bool("DRAW_SKELETON", flags_.draw_skeleton);
    }

    // VIEW_MODE=hand → HAND; =person (default) → PERSON.
    static int env_view_mode(const char* name, int def)
    {
        const char* s = getenv(name);
        if (!s || !*s) return def;
        if (s[0] == 'h' || s[0] == 'H') return VIEW_HAND;
        if (s[0] == 'p' || s[0] == 'P') return VIEW_PERSON;
        return def;
    }

    // Parse a float env into [lo,hi]; keep default on missing/empty/garbage/trailing-junk/
    // non-finite/out-of-range (e.g. "0.5abc" is rejected, not silently truncated to 0.5).
    static float env_float(const char* name, float def, float lo, float hi)
    {
        const char* s = getenv(name);
        if (!s || !*s) return def;
        char* end = nullptr;
        float v = strtof(s, &end);
        if (end == s) return def;
        while (*end == ' ' || *end == '\t' || *end == '\n' || *end == '\r') ++end;
        if (*end != '\0' || !std::isfinite(v) || v < lo || v > hi) return def;
        return v;
    }

    // BOX_STYLE=corner → 4 corner marks (true); =full → rectangle (false); else default.
    static bool env_box_corner(const char* name, bool def)
    {
        const char* s = getenv(name);
        if (!s || !*s) return def;
        if (s[0] == 'f' || s[0] == 'F') return false;  // "full"
        if (s[0] == 'c' || s[0] == 'C') return true;   // "corner"
        return def;
    }

    // Truthy if the first char is 1/t/T/y/Y; missing/empty → default; anything else → false.
    static bool env_bool(const char* name, bool def)
    {
        const char* s = getenv(name);
        if (!s || !*s) return def;
        const char c = s[0];
        return (c == '1' || c == 't' || c == 'T' || c == 'y' || c == 'Y');
    }

    mutable std::mutex mu_;
    RuntimeFlags       flags_;
};

} // namespace AI

#endif // AI_RUNTIME_CONFIG_H
