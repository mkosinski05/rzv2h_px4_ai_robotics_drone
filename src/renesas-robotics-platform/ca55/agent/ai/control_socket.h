/*
 * Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file control_socket.h
 * @brief Runtime control + telemetry bridge to the custom QGroundControl (UDP/JSON).
 *
 * Phase B (QGC→agent): listen on CONTROL_UDP_PORT (default 50020). Each datagram is one JSON
 * object; recognized keys are applied to RuntimeConfig atomically at runtime (no restart),
 * unknown keys ignored, malformed JSON dropped. B1 keys: draw_pose, draw_hand, box_style,
 * person_conf_min. (demo_mode / video_fps / video_zoom / lock / unlock land in later increments.)
 *
 * Phase C (agent→QGC): every ~700 ms send a Telemetry JSON to the QGC host (IP learned from the
 * source address of the last control datagram) on TELEMETRY_PORT (default 50021).
 *
 * Header-only (mirrors runtime_config.h) so it needs no agent CMake change.
 */
#ifndef AI_CONTROL_SOCKET_H
#define AI_CONTROL_SOCKET_H

#include "runtime_config.h"
#include "agent_telemetry.h"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>

namespace AI {

class ControlSocket {
public:
    ControlSocket() = default;
    ~ControlSocket() { stop(); }
    ControlSocket(const ControlSocket&) = delete;
    ControlSocket& operator=(const ControlSocket&) = delete;

    bool start()
    {
        port_ctrl_ = env_int("CONTROL_UDP_PORT", 50020);
        port_tel_  = env_int("TELEMETRY_PORT", 50021);
        port_demo_ = env_int("DEMO_STATE_PORT", 50015);   // localhost broadcast of demo_mode; 0=off
        demo_dst_.sin_family = AF_INET;
        demo_dst_.sin_port   = htons((uint16_t)port_demo_);
        inet_aton("127.0.0.1", &demo_dst_.sin_addr);      // same-board active-track bridge

        // Optional source pinning: CONTROL_PEER=<QGC IP> drops control datagrams from any other
        // host (and, since only accepted datagrams move the telemetry target, pins telemetry to
        // that peer too). Unset = accept any source — the default, for the isolated point-to-point
        // WiFi-AP demo link where the agent and QGC are the only hosts.
        if (const char* peer = getenv("CONTROL_PEER")) {
            if (*peer && inet_aton(peer, &peer_) && peer_.s_addr != INADDR_NONE) {
                peer_set_ = true;
                fprintf(stderr, "[ctrl] pinned to peer %s\n", peer);
            }
        }

        rx_fd_ = socket(AF_INET, SOCK_DGRAM, 0);
        if (rx_fd_ < 0) { fprintf(stderr, "[ctrl] socket() failed\n"); return false; }
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_addr.s_addr = htonl(INADDR_ANY);
        a.sin_port = htons((uint16_t)port_ctrl_);
        if (bind(rx_fd_, (sockaddr*)&a, sizeof(a)) < 0) {
            fprintf(stderr, "[ctrl] bind(:%d) failed\n", port_ctrl_);
            close(rx_fd_); rx_fd_ = -1; return false;
        }
        timeval tv{0, 500000};  // 0.5s recv timeout so the thread can observe stop()
        setsockopt(rx_fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

        tx_fd_ = socket(AF_INET, SOCK_DGRAM, 0);  // telemetry sender (may stay -1; non-fatal)

        running_.store(true);
        rx_thr_ = std::thread(&ControlSocket::rx_loop, this);
        tx_thr_ = std::thread(&ControlSocket::tx_loop, this);
        fprintf(stderr, "[ctrl] control udp:%d  telemetry→:%d\n", port_ctrl_, port_tel_);
        return true;
    }

    void stop()
    {
        if (!running_.exchange(false)) return;
        if (rx_thr_.joinable()) rx_thr_.join();
        if (tx_thr_.joinable()) tx_thr_.join();
        if (rx_fd_ >= 0) { close(rx_fd_); rx_fd_ = -1; }
        if (tx_fd_ >= 0) { close(tx_fd_); tx_fd_ = -1; }
    }

private:
    // ── tiny defensive JSON scalar extractor (flat keys; trusted local QGC link) ──────────────
    static bool is_ws(char c)    { return c == ' ' || c == '\t' || c == '\n' || c == '\r'; }
    // A scalar token must end at a JSON structural delimiter — this rejects trailing junk such
    // as "trueXYZ" or "1abc" that the old prefix match silently accepted.
    static bool is_delim(char c) { return c == '\0' || c == ',' || c == '}' || c == ']' || is_ws(c); }

    // Find the value text for a top-level (object-scope, depth 1) key. Walks the buffer tracking
    // JSON string context and nesting depth so a "key" substring appearing INSIDE a value string
    // (e.g. {"note":"bad \"unlock\":x", ...}) or a nested object is never matched — the earlier
    // "preceding char" heuristic was quote-blind ('{'/','/space all occur inside strings too).
    static const char* find_val(const char* s, const char* key)
    {
        const size_t klen = strlen(key);
        bool in_str = false;
        int  depth  = 0;
        for (const char* p = s; *p; ++p) {
            if (in_str) {                                    // inside a string: skip to its close
                if (*p == '\\' && p[1]) { ++p; continue; }   // honor \" / \\ escapes
                if (*p == '"') in_str = false;
                continue;
            }
            if (*p == '{' || *p == '[') { ++depth; continue; }
            if (*p == '}' || *p == ']') { --depth; continue; }
            if (*p == '"') {
                // A quote at object scope opens either a key or a string value. Match our key only
                // at depth 1 and only when the quoted token is exactly `key` followed by ':'.
                if (depth == 1 && !strncmp(p + 1, key, klen) && p[1 + klen] == '"') {
                    const char* v = p + 1 + klen + 1;        // just past the key's closing quote
                    while (is_ws(*v)) ++v;
                    if (*v == ':') {
                        ++v;
                        while (is_ws(*v)) ++v;
                        return v;
                    }
                }
                in_str = true;                               // not our key → it's a string token
            }
        }
        return nullptr;
    }
    static bool json_bool(const char* s, const char* key, bool& out)
    {
        const char* v = find_val(s, key);
        if (!v) return false;
        if (!strncmp(v, "true", 4)  && is_delim(v[4])) { out = true;  return true; }
        if (!strncmp(v, "false", 5) && is_delim(v[5])) { out = false; return true; }
        if (v[0] == '1' && is_delim(v[1])) { out = true;  return true; }
        if (v[0] == '0' && is_delim(v[1])) { out = false; return true; }
        return false;
    }
    static bool json_num(const char* s, const char* key, double& out)
    {
        const char* v = find_val(s, key);
        if (!v) return false;
        char* e = nullptr;
        double d = strtod(v, &e);
        if (e == v || !std::isfinite(d)) return false;  // no digits or NaN/Inf → reject
        while (is_ws(*e)) ++e;
        if (!is_delim(*e)) return false;                // trailing junk → reject
        out = d;
        return true;
    }
    static bool json_str(const char* s, const char* key, std::string& out)
    {
        const char* v = find_val(s, key);
        if (!v || *v != '"') return false;
        const char* e = strchr(v + 1, '"');
        if (!e) return false;
        out.assign(v + 1, (size_t)(e - (v + 1)));
        return true;
    }
    // Extract the brace-balanced sub-object for `key` (e.g. lock:{...}) into out.
    static bool json_obj(const char* s, const char* key, std::string& out)
    {
        const char* v = find_val(s, key);
        if (!v || *v != '{') return false;
        bool in_str = false;
        int  depth  = 0;
        for (const char* p = v; *p; ++p) {
            if (in_str) {                                    // brace inside a string is not nesting
                if (*p == '\\' && p[1]) { ++p; continue; }
                if (*p == '"') in_str = false;
                continue;
            }
            if (*p == '"') { in_str = true; continue; }
            if (*p == '{') ++depth;
            else if (*p == '}' && --depth == 0) { out.assign(v, (size_t)(p - v + 1)); return true; }
        }
        return false;
    }
    static float clamp01(double d)
    {
        if (!std::isfinite(d)) return 0.0f;   // never store NaN/Inf into shared config
        return d < 0.0 ? 0.0f : (d > 1.0 ? 1.0f : (float)d);
    }

    // Monotonic microseconds for the force_offboard heartbeat watchdog (immune to wall-clock steps).
    static long long steady_us()
    {
        return std::chrono::duration_cast<std::chrono::microseconds>(
                   std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    static int env_int(const char* name, int def)
    {
        const char* s = getenv(name);
        if (!s || !*s) return def;
        char* e = nullptr;
        long v = strtol(s, &e, 10);
        if (e == s || v < 1 || v > 65535) return def;
        return (int)v;
    }

    // Decode recognized keys, then commit ONLY the present fields under one lock (RuntimeConfig::
    // update). Parsing happens with no lock held; the commit never writes the whole struct back,
    // so a concurrent consume_lock_cmd()/update() can't be clobbered and absent keys keep value.
    // Returns true iff at least one recognized field/command was applied (a malformed or
    // unrecognized datagram returns false and is dropped without touching config or telemetry).
    bool apply_json(const char* s)
    {
        bool   b; double d; std::string str;
        bool   set_dp = false,   dp   = false;
        bool   set_dh = false,   dh   = false;
        bool   set_box = false,  box  = false;
        bool   set_conf = false; float conf = 0.0f;
        bool   set_fps = false;  int   fps  = 0;
        bool   set_zoom = false; float zoom = 1.0f;
        bool   set_demo = false; int   demo = DEMO_NORMAL;
        bool   set_view = false; int   view = VIEW_PERSON;
        bool   set_skel = false; bool  skel = true;
        bool   set_fo = false;   bool  fo = false;   // force_offboard (bench-safety toggle)
        bool   set_await = false; bool aw = false;    // hand_await (RC hand-demo wait-for-best-hand)
        bool   hb_seen = false;                       // heartbeat datagram (liveness refresh)
        int    lock_cmd = 0;     // 0=none, 1=lock, 2=unlock
        float  lx = 0.0f, ly = 0.0f; bool lhand = false;

        if (json_bool(s, "draw_pose", b)) { set_dp = true; dp = b; }
        if (json_bool(s, "draw_hand", b)) { set_dh = true; dh = b; }
        if (json_str(s, "box_style", str)) {
            if (str == "corner")    { set_box = true; box = true; }
            else if (str == "full") { set_box = true; box = false; }
        }
        // An explicit conf_min overrides the hand detector's HAND_YOLOX_CONF default.
        // person_conf_min remains a back-compat alias.
        if (json_num(s, "conf_min", d)        && d >= 0.0 && d <= 1.0) { set_conf = true; conf = (float)d; }
        if (json_num(s, "person_conf_min", d) && d >= 0.0 && d <= 1.0) { set_conf = true; conf = (float)d; }
        if (json_num(s, "video_fps", d)  && d >= 1.0 && d <= 60.0)     { set_fps = true;  fps  = (int)d; }
        if (json_num(s, "video_zoom", d) && d >= 1.0 && d <= 4.0)      { set_zoom = true; zoom = (float)d; }
        if (json_str(s, "demo_mode", str)) {
            set_demo = true;
            demo = (str == "hand_tilt")    ? DEMO_HAND_TILT
                 : (str == "active_track") ? DEMO_ACTIVE_TRACK
                                           : DEMO_NORMAL;
        }
        if (json_str(s, "view_mode", str)) {
            if (str == "hand")        { set_view = true; view = VIEW_HAND; }
            else if (str == "person") { set_view = true; view = VIEW_PERSON; }
        }
        if (json_bool(s, "draw_skeleton", b)) { set_skel = true; skel = b; }
        // force_offboard (SAFETY): sent on toggle AND in every ~2 Hz heartbeat (idempotent source
        // of truth). heartbeat(true) is the liveness marker that also carries force_offboard. Either
        // key refreshes the watchdog timer (tx_loop revokes force_offboard if it goes >2 s stale).
        if (json_bool(s, "force_offboard", b)) { set_fo = true; fo = b; }
        // hand_await: qgc_track_bridge toggles this on the arm/OFFBOARD edge of the RC hand demo
        // (true = start waiting for + auto-locking the best hand; false = pilot disarmed/killed/left
        // OFFBOARD → stop). Not heartbeat-gated (it is torn down explicitly by the bridge edge).
        if (json_bool(s, "hand_await", b)) { set_await = true; aw = b; }
        if (json_bool(s, "heartbeat", b) && b)   hb_seen = true;
        // Lock / unlock (B2). lock:{x,y,type} → one-shot lock command resolved by the streamer.
        bool ub;
        if (json_bool(s, "unlock", ub) && ub) lock_cmd = 2;
        std::string lk;
        if (json_obj(s, "lock", lk)) {
            double dx, dy;                              // json_num already rejects NaN/Inf
            std::string lt;
            json_str(lk.c_str(), "type", lt);
            bool best = false;
            if (json_bool(lk.c_str(), "best", best) && best) {
                // Auto-pick lock: lock:{type:"hand"|"person", best:true} with NO x/y — the streamer
                // selects the highest-score box of that type. Signalled by the sentinel lx=ly=-1
                // (out of the normalized [0,1] range). Used by qgc_track_bridge to auto-lock the
                // best hand when the RC arm switch is flipped (RC-only hand-gesture demo).
                lock_cmd = 1;
                lx = -1.0f; ly = -1.0f;
                lhand = (lt == "hand");
            } else if (json_num(lk.c_str(), "x", dx) && json_num(lk.c_str(), "y", dy)) {
                lock_cmd = 1;
                lx = clamp01(dx); ly = clamp01(dy);
                lhand = (lt == "hand");
            }
        }

        const bool applied = set_dp || set_dh || set_box || set_conf || set_fps ||
                             set_zoom || set_demo || set_view || set_skel || set_fo ||
                             set_await || hb_seen || (lock_cmd != 0);
        if (!applied) return false;

        RuntimeConfig::instance().update([&](RuntimeFlags& f) {
            if (set_dp)   f.draw_pose       = dp;
            if (set_dh)   f.draw_hand       = dh;
            if (set_box)  f.box_corner      = box;
            if (set_conf) {
                f.person_conf_min = conf;
                f.conf_min_overridden = true;
            }
            if (set_fps)  f.video_fps       = fps;
            if (set_zoom) f.video_zoom      = zoom;
            if (set_demo) {
                // force_offboard (bench-arm bypass) is LATCHED across arm/disarm and is reset ONLY
                // by a demo-mode switch (here) or an agent restart/reboot (RuntimeFlags default
                // false). Switching demo (normal/active_track/hand_tilt) is the safety boundary that
                // clears the bypass so it can never leak between demos.
                if (f.demo_mode != demo) { f.force_offboard = false; f.hand_await = false; }
                f.demo_mode = demo;
            }
            if (set_view) f.view_mode       = view;
            if (set_skel) f.draw_skeleton   = skel;
            if (set_fo)   f.force_offboard  = fo;
            if (set_await) f.hand_await     = aw;
            if (lock_cmd) {
                f.lock_cmd = lock_cmd;
                if (lock_cmd == 1) { f.lock_x = lx; f.lock_y = ly; f.lock_hand = lhand; }
            }
        });
        // Any force_offboard/heartbeat datagram refreshes the watchdog clock; log only the edges.
        if (set_fo || hb_seen) last_fo_hb_us_.store(steady_us());
        if (set_fo && fo_state_.exchange(fo) != fo)
            fprintf(stderr, "[ctrl] force_offboard %s\n",
                    fo ? "ENABLED (bench bypass permitted — props off)" : "DISABLED (stock arming)");
        return true;
    }

    void rx_loop()
    {
        char buf[2048];
        while (running_.load()) {
            sockaddr_in src{};
            socklen_t sl = sizeof(src);
            ssize_t n = recvfrom(rx_fd_, buf, sizeof(buf) - 1, 0, (sockaddr*)&src, &sl);
            if (n <= 0) continue;  // timeout / error → re-check running_
            buf[n] = '\0';
            if (peer_set_ && src.sin_addr.s_addr != peer_.s_addr)
                continue;          // datagram from an unexpected source → drop
            // Only a VALID control message (a recognized key applied) (re)points telemetry, so a
            // stray or spoofed datagram with no recognized key cannot redirect our telemetry.
            if (apply_json(buf)) {
                std::lock_guard<std::mutex> lk(qgc_mu_);
                qgc_addr_ = src.sin_addr;
                have_qgc_ = true;
            }
        }
    }

    void tx_loop()
    {
        while (running_.load()) {
            // 5 Hz (was ~1.4): the link is lossy 2.4 GHz WiFi (USB3 RFI), so a higher send rate
            // lets more telemetry survive packet loss → QGC stays "live" instead of flickering stale.
            for (int i = 0; i < 2 && running_.load(); ++i) usleep(100000);  // ~200 ms
            if (!running_.load() || tx_fd_ < 0) continue;

            // force_offboard is LATCHED (user requirement): once QGC enables the bench-arm bypass it
            // must persist across arm/disarm cycles and is cleared ONLY by a demo-mode switch (see
            // handle_json's set_demo branch) or an agent restart/reboot (default false). The old
            // "revoke if QGC heartbeat >2 s stale" watchdog is intentionally removed — it disabled
            // the bypass on every disarm (QGC stops the heartbeat when disarmed) and on any brief
            // link drop, which is exactly the behaviour the user asked to eliminate for the
            // props-off headball demo. (Trade-off: a dropped QGC link no longer auto-revokes the
            // bypass; it stays until a demo switch or reboot.)

            // Broadcast demo_mode to the same-board active-track bridge (engage-permit chain).
            // 5 Hz refresh lets the bridge's freshness gate fail safe if the agent dies.
            if (port_demo_ > 0) {
                // DMOD v2: carries force_offboard alongside demo_mode so the bridge can republish a
                // fail-closed bench-arm permit to the controller. The packet stays a superset of v1
                // (same first 8 bytes); consumers gate on the version field, so a v1 reader that only
                // knows 8 bytes still parses demo_mode and simply never sees force_offboard.
                struct __attribute__((packed)) DemoPkt {
                    uint32_t magic; uint16_t version; uint16_t demo_mode;
                    uint16_t force_offboard; uint16_t reserved;
                } dp;
                const RuntimeFlags rfm = RuntimeConfig::instance().get();
                dp.magic          = 0x444D4F44U;  // 'DMOD'
                dp.version        = 2;
                dp.demo_mode      = (uint16_t)rfm.demo_mode;
                dp.force_offboard = (uint16_t)(rfm.force_offboard ? 1 : 0);
                dp.reserved       = 0;
                sendto(tx_fd_, &dp, sizeof(dp), 0, (const sockaddr*)&demo_dst_, sizeof(demo_dst_));
            }

            in_addr dst{};
            bool have;
            {
                std::lock_guard<std::mutex> lk(qgc_mu_);
                have = have_qgc_;
                dst  = qgc_addr_;
            }
            if (!have) continue;  // no QGC yet (nothing has sent us a control datagram)
            Telemetry::instance().set_cpu(read_cpu_pct());
            const TelemetrySnapshot t = Telemetry::instance().get();
            // Echo the current config so QGC re-syncs its UI when it restarts while the board stays
            // online (QGC adopts these read-only on reconnect). force_offboard is deliberately NOT
            // echoed — QGC owns it (the agent must never re-assert a bench bypass QGC didn't toggle).
            const RuntimeFlags rf = RuntimeConfig::instance().get();
            const char* dm = (rf.demo_mode == DEMO_HAND_TILT)    ? "hand_tilt"
                           : (rf.demo_mode == DEMO_ACTIVE_TRACK) ? "active_track" : "normal";
            const char* vm = (rf.view_mode == VIEW_HAND) ? "hand" : "person";
            const char* bs = rf.box_corner ? "corner" : "full";
            char j[768];
            int len = snprintf(j, sizeof(j),
                "{\"cpu_ca55\":%.1f,\"infer_pose_ms\":%.1f,\"infer_hand_ms\":%.1f,"
                "\"overlay_fps\":%.1f,\"encode_fps\":%.1f,\"stream_kbps\":%.0f,\"packet_loss\":%.1f,"
                "\"demo_mode\":\"%s\",\"view_mode\":\"%s\",\"conf_min\":%.2f,\"draw_skeleton\":%s,"
                "\"box_style\":\"%s\",\"video_fps\":%d,\"video_zoom\":%.2f}",
                t.cpu_ca55, t.infer_pose_ms, t.infer_hand_ms, t.overlay_fps,
                t.encode_fps, t.stream_kbps, t.packet_loss,
                dm, vm, rf.person_conf_min, rf.draw_skeleton ? "true" : "false",
                bs, rf.video_fps, rf.video_zoom);
            if (len <= 0) continue;
            sockaddr_in d{};
            d.sin_family = AF_INET;
            d.sin_addr   = dst;
            d.sin_port   = htons((uint16_t)port_tel_);
            sendto(tx_fd_, j, (size_t)len, 0, (sockaddr*)&d, sizeof(d));
        }
    }

    // Aggregate CA55 CPU% from /proc/stat deltas between calls.
    float read_cpu_pct()
    {
        FILE* f = fopen("/proc/stat", "r");
        if (!f) return 0.0f;
        unsigned long long u = 0, n = 0, s = 0, idle = 0, io = 0, irq = 0, sirq = 0, steal = 0;
        int got = fscanf(f, "cpu %llu %llu %llu %llu %llu %llu %llu %llu",
                         &u, &n, &s, &idle, &io, &irq, &sirq, &steal);
        fclose(f);
        if (got < 4) return 0.0f;
        const unsigned long long total = u + n + s + idle + io + irq + sirq + steal;
        const unsigned long long idl   = idle + io;
        const unsigned long long dt = total - prev_total_;
        const unsigned long long di = idl - prev_idle_;
        prev_total_ = total;
        prev_idle_  = idl;
        if (prev_total_ == total && dt == 0) return 0.0f;
        if (dt == 0) return 0.0f;
        return 100.0f * (float)(dt - di) / (float)dt;
    }

    std::atomic<bool> running_{false};
    int rx_fd_ = -1, tx_fd_ = -1;
    int port_ctrl_ = 50020, port_tel_ = 50021, port_demo_ = 50015;
    sockaddr_in demo_dst_{};
    std::thread rx_thr_, tx_thr_;
    std::mutex  qgc_mu_;
    in_addr     qgc_addr_{};
    bool        have_qgc_ = false;
    in_addr     peer_{};            // CONTROL_PEER pin (valid only when peer_set_)
    bool        peer_set_ = false;
    unsigned long long prev_total_ = 0, prev_idle_ = 0;
    std::atomic<long long> last_fo_hb_us_{0};  // last force_offboard/heartbeat arrival; 0 = none yet
    std::atomic<bool>      fo_state_{false};   // mirror of force_offboard for edge logging + watchdog
};

} // namespace AI

#endif // AI_CONTROL_SOCKET_H
