/*
 * Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file agent_target.h
 * @brief Publish the agent's currently locked follow-target to a downstream consumer (UDP).
 *
 * B5 demo_mode (active_track): when a person is locked in the agent (manual QGC click or the
 * lock-overlay), the agent emits the locked bounding box so an active-track bridge can map it to
 * a track id and drive px4_follower. This is the agent → follow-path output that did not exist
 * before (the agent only published raw detections/pose/hand).
 *
 * Wire format (28 bytes, packed, little-endian — mirrors the inbound lock_overlay 'CTKL' packet):
 *     uint32 magic   = 0x41544754 ('ATGT')
 *     uint16 version = 1
 *     uint16 flags   bit0 = locked, bit1 = is_hand
 *     uint32 track_id
 *     float32 x1, y1, x2, y2     // NORMALIZED [0,1] within the camera frame
 *
 * Destination: AGENT_TARGET_IP (default 127.0.0.1) : AGENT_TARGET_PORT (default 50014; 0 = off).
 * Header-only (mirrors control_socket.h / agent_telemetry.h) so it needs no agent CMake change.
 */
#ifndef AI_AGENT_TARGET_H
#define AI_AGENT_TARGET_H

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

namespace AI {

constexpr uint32_t AGENT_TARGET_MAGIC   = 0x41544754U;  // 'ATGT'
constexpr uint16_t AGENT_TARGET_VERSION = 1;

class AgentTarget {
public:
    static AgentTarget& instance()
    {
        static AgentTarget s;   // lazy: socket opened once on first use
        return s;
    }

    // Drive the follow-target output from the streamer's per-frame lock state. Sends a "locked"
    // datagram while a target is held in active_track, and exactly ONE "unlocked" datagram on the
    // held→released edge (or when active_track is left) so the downstream bridge clears the
    // follow target instead of chasing a ghost. No-op when the sender is disabled.
    //   active_track : the demo is in active_track mode
    //   locked       : a person is currently locked (hint.active)
    void publish_state(bool active_track, bool locked, uint32_t track_id,
                       float nx1, float ny1, float nx2, float ny2)
    {
        if (fd_ < 0) return;
        if (active_track && locked) {
            send_pkt(true, track_id, nx1, ny1, nx2, ny2);
            last_locked_ = true;
            unlock_repeat_ = 0;
        } else if (last_locked_) {                       // released, or left active_track
            send_pkt(false, track_id, 0.0f, 0.0f, 0.0f, 0.0f);
            last_locked_ = false;
            // Repeat the unlock on the next few frames: a single best-effort UDP datagram can be
            // dropped, and the consumer would then keep following a ghost. (The consumer also
            // applies a no-ATGT stale-timeout as a second line of defense.)
            unlock_repeat_ = 4;
        } else if (unlock_repeat_ > 0) {
            send_pkt(false, 0, 0.0f, 0.0f, 0.0f, 0.0f);
            --unlock_repeat_;
        }
    }

    bool enabled() const { return fd_ >= 0; }

    ~AgentTarget() { if (fd_ >= 0) close(fd_); }
    AgentTarget(const AgentTarget&) = delete;
    AgentTarget& operator=(const AgentTarget&) = delete;

private:
    AgentTarget()
    {
        const int port = env_int("AGENT_TARGET_PORT", 50014);
        if (port <= 0) return;                       // disabled
        const char* ip = getenv("AGENT_TARGET_IP");
        const std::string ips = (ip && *ip) ? ip : "127.0.0.1";
        in_addr a{};
        if (inet_aton(ips.c_str(), &a) != 1) {
            fprintf(stderr, "[atgt] bad AGENT_TARGET_IP '%s' — disabled\n", ips.c_str());
            return;
        }
        fd_ = socket(AF_INET, SOCK_DGRAM, 0);
        if (fd_ < 0) return;
        dst_.sin_family = AF_INET;
        dst_.sin_port   = htons((uint16_t)port);
        dst_.sin_addr   = a;
        fprintf(stderr, "[atgt] agent follow-target → %s:%d\n", ips.c_str(), port);
    }

    void send_pkt(bool locked, uint32_t track_id, float nx1, float ny1, float nx2, float ny2)
    {
        struct __attribute__((packed)) Pkt {
            uint32_t magic; uint16_t version; uint16_t flags; uint32_t track_id;
            float x1, y1, x2, y2;
        } p;
        p.magic    = AGENT_TARGET_MAGIC;
        p.version  = AGENT_TARGET_VERSION;
        p.flags    = (uint16_t)(locked ? 1u : 0u);       // bit0=locked (bit1=is_hand reserved)
        p.track_id = track_id;
        p.x1 = clamp01(nx1); p.y1 = clamp01(ny1);
        p.x2 = clamp01(nx2); p.y2 = clamp01(ny2);
        if (sendto(fd_, &p, sizeof(p), 0, (const sockaddr*)&dst_, sizeof(dst_)) < 0) {
            static bool warned = false;
            if (!warned) { warned = true; fprintf(stderr, "[atgt] sendto failed: %s\n", strerror(errno)); }
        }
    }

    static float clamp01(float v) { return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v); }

    static int env_int(const char* name, int def)
    {
        const char* s = getenv(name);
        if (!s || !*s) return def;
        char* e = nullptr;
        long v = strtol(s, &e, 10);
        if (e == s || v < 0 || v > 65535) return def;
        return (int)v;
    }

    int        fd_ = -1;
    bool       last_locked_ = false;   // for the held→released unlock edge
    int        unlock_repeat_ = 0;     // frames left to re-send the unlock datagram
    sockaddr_in dst_{};
};

} // namespace AI

#endif // AI_AGENT_TARGET_H
