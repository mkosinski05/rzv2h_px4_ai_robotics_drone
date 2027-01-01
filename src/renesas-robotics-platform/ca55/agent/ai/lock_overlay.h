/**
 * lock_overlay.h
 *
 * Receives compact lock-state packets from qgc_track_bridge over UDP and
 * exposes a draw helper that highlights the locked target's bounding box
 * in cyan (over the existing red-ish per-class detection rectangles).
 *
 * Wire format — fixed 28 bytes, little-endian, matches
 * qgc_track_bridge/bridge_node.py::_send_overlay():
 *
 *     uint32 magic    = 0x4C4B5443 ('CTKL')
 *     uint16 version  = 1
 *     uint16 flags    bit0 = locked
 *     uint32 track_id
 *     float32 x1, y1, x2, y2     // pixel coords in camera frame
 *
 * Threading: a single listener thread updates an atomic snapshot. Drawing
 * happens on the streamer thread. We accept the (~33 ms) staleness window
 * inherent to a 30-Hz UDP feed; a single mutex protects the snapshot.
 *
 * If the bridge stops sending, the snapshot becomes stale; we age it out
 * after 500 ms so a dropped sender doesn't leave a stuck cyan box.
 */
#pragma once

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#include <pthread.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <mutex>

#include "draw_utils.h"  // draw_rect / draw_pixel / draw_text (namespace AI)

namespace AI {

constexpr uint32_t LOCK_OVERLAY_MAGIC   = 0x4C4B5443U;  // 'CTKL'
constexpr uint16_t LOCK_OVERLAY_VERSION = 1;
constexpr int      LOCK_OVERLAY_PORT    = 50013;
constexpr int      LOCK_OVERLAY_STALE_MS = 500;

struct LockSnapshot {
    bool     locked  = false;
    uint32_t id      = 0;
    float    x1 = 0, y1 = 0, x2 = 0, y2 = 0;   // pixel coords
    std::chrono::steady_clock::time_point t{};
};

class LockOverlay {
public:
    static LockOverlay& instance() {
        static LockOverlay s;
        return s;
    }

    /** Spawn the listener thread (idempotent). Returns true if running. */
    bool start(int port = LOCK_OVERLAY_PORT) {
        std::lock_guard<std::mutex> g(start_mu_);
        if (running_) return true;

        sock_ = socket(AF_INET, SOCK_DGRAM, 0);
        if (sock_ < 0) return false;

        int reuse = 1;
        setsockopt(sock_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

        // 100 ms recv timeout so the thread can poll running_ promptly.
        struct timeval tv { 0, 100'000 };
        setsockopt(sock_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

        sockaddr_in a{};
        a.sin_family      = AF_INET;
        a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        a.sin_port        = htons(port);
        if (bind(sock_, reinterpret_cast<sockaddr*>(&a), sizeof(a)) < 0) {
            close(sock_); sock_ = -1; return false;
        }

        running_.store(true, std::memory_order_release);
        if (pthread_create(&thread_, nullptr, &LockOverlay::thread_entry, this) != 0) {
            running_.store(false, std::memory_order_release);
            close(sock_); sock_ = -1; return false;
        }
        return true;
    }

    void stop() {
        std::lock_guard<std::mutex> g(start_mu_);
        if (!running_.load()) return;
        running_.store(false, std::memory_order_release);
        if (sock_ >= 0) {
            // shutdown to unblock recvfrom faster; close in thread on exit
            shutdown(sock_, SHUT_RDWR);
        }
        pthread_join(thread_, nullptr);
        if (sock_ >= 0) { close(sock_); sock_ = -1; }
    }

    /** Returns the current snapshot or {locked=false} if stale. */
    LockSnapshot get() const {
        std::lock_guard<std::mutex> g(snap_mu_);
        if (!snap_.locked) return snap_;
        auto age_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - snap_.t).count();
        if (age_ms > LOCK_OVERLAY_STALE_MS) {
            LockSnapshot s = snap_;
            s.locked = false;
            return s;
        }
        return snap_;
    }

private:
    LockOverlay() = default;
    ~LockOverlay() { stop(); }
    LockOverlay(const LockOverlay&)            = delete;
    LockOverlay& operator=(const LockOverlay&) = delete;

    static void* thread_entry(void* p) {
        static_cast<LockOverlay*>(p)->run();
        return nullptr;
    }

    void run() {
        uint8_t buf[64];
        while (running_.load(std::memory_order_acquire)) {
            ssize_t n = recv(sock_, buf, sizeof(buf), 0);
            if (n < 0) continue;
            if (n != 28) continue;

            uint32_t magic;   std::memcpy(&magic,    buf + 0,  4);
            uint16_t version; std::memcpy(&version,  buf + 4,  2);
            uint16_t flags;   std::memcpy(&flags,    buf + 6,  2);
            uint32_t id;      std::memcpy(&id,       buf + 8,  4);
            float    x1,y1,x2,y2;
            std::memcpy(&x1, buf + 12, 4);
            std::memcpy(&y1, buf + 16, 4);
            std::memcpy(&x2, buf + 20, 4);
            std::memcpy(&y2, buf + 24, 4);

            if (magic != LOCK_OVERLAY_MAGIC) continue;
            if (version != LOCK_OVERLAY_VERSION) continue;

            LockSnapshot s;
            s.locked = (flags & 0x1) != 0;
            s.id     = id;
            s.x1 = x1; s.y1 = y1; s.x2 = x2; s.y2 = y2;
            s.t      = std::chrono::steady_clock::now();

            std::lock_guard<std::mutex> g(snap_mu_);
            snap_ = s;
        }
    }

    std::atomic<bool> running_{false};
    pthread_t         thread_{};
    int               sock_{-1};
    std::mutex        start_mu_;

    mutable std::mutex snap_mu_;
    LockSnapshot       snap_;
};

/**
 * Draw the lock highlight on top of detection boxes.
 *
 * Cyan, 4-pixel border; small "LOCK #<id>" text above so the operator can
 * tell at a glance which track is engaged. No-op when no lock is active or
 * when bbox is degenerate.
 */
inline void draw_lock_overlay(uint8_t* bgr, int cam_w, int cam_h)
{
    LockSnapshot s = LockOverlay::instance().get();
    if (!s.locked) return;

    int x1 = (int)s.x1, y1 = (int)s.y1, x2 = (int)s.x2, y2 = (int)s.y2;
    if (x1 < 0) x1 = 0;
    if (y1 < 0) y1 = 0;
    if (x2 >= cam_w) x2 = cam_w - 1;
    if (y2 >= cam_h) y2 = cam_h - 1;
    if (x1 >= x2 || y1 >= y2) return;

    // Cyan = (0, 255, 255) RGB. 4 px stroke via draw_rect's thickness loop.
    draw_rect(bgr, cam_w, cam_h, x1, y1, x2, y2,
              /*r*/0, /*g*/255, /*b*/255, /*thickness*/4);

    char label[32];
    snprintf(label, sizeof(label), "LOCK #%u", s.id);
    int lw = (int)strlen(label) * 6 + 2;
    int ly = y1 - 11;
    if (ly < 0) ly = y2 + 2;
    for (int yy = ly; yy < ly + 9 && yy < cam_h; ++yy)
        for (int xx = x1; xx < x1 + lw && xx < cam_w; ++xx)
            draw_pixel(bgr, cam_w, cam_h, xx, yy, 0, 64, 64);
    draw_text(bgr, cam_w, cam_h, x1 + 1, ly + 1, label, 0, 255, 255);
}

}  // namespace AI
