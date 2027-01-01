// POSIX SHM SPSC queues: pose keypoints + hand landmarks.
//
// Producer : CustomXRCEAgent/ai_thread.cpp  (calls shm_producer_open, owns lifecycle)
// Consumer : gesture_classifier/classifier_node.cpp  (calls shm_consumer_open)
//
// This header is the single source of truth consumed by both binaries.
// The agent's CMakeLists.txt adds the gesture_classifier include tree so both
// sides compile against the same struct layout.
//
// SHM object names:  /rzv2h_pose  /rzv2h_hand
//
// Lifecycle:
//   Producer open  — shm_producer_open: open-or-create (no O_TRUNC), reset ring
//                    in-place using odd/even epoch handshake, bump epoch to signal
//                    readiness.  The name is NEVER unlinked so consumer can remap
//                    after a producer restart without remounting.
//   Producer close — shm_producer_close: munmap only; SHM persists until reboot.
//   Consumer open  — shm_consumer_open: open existing name; validate ABI guard.
//   Consumer close — shm_consumer_close: munmap only.
//
// Restart safety (odd/even epoch seqlock):
//   Producer sets epoch ODD before touching slots, EVEN after.
//   Consumer checks epoch before and after reading each slot; discards on odd or
//   mismatch.  The seqlock is the primary correctness guard.  systemd BindsTo=
//   in ros2-gesture.service stops the consumer when the agent deactivates,
//   reducing the window where a stale mmap stays live; it is not a hard ordering
//   guarantee and should not be relied upon as the sole protection.
#pragma once

#include <atomic>
#include <cstdint>
#include <cstring>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace rzv2h_shm {

static_assert(std::atomic<uint32_t>::is_always_lock_free,
              "uint32_t must be lock-free for SPSC queue in shared memory");

// ─── ABI identity ─────────────────────────────────────────────────────────────
static constexpr uint32_t kShmMagic  = 0x52565348u;  // "RVSH"
static constexpr uint32_t kShmAbiVer = 2u;            // bump when layout changes

// ─── Ring depth (power-of-two) ────────────────────────────────────────────────
static constexpr uint32_t SHM_CAPACITY = 4u;
static_assert((SHM_CAPACITY & (SHM_CAPACITY - 1u)) == 0u,
              "SHM_CAPACITY must be a power of 2");

// ─── Pose wire layout ────────────────────────────────────────────────────────
// Mirrors the UDP v3 protocol; coords are in model space (scale by
// frame_w/model_size to obtain camera pixels).
static constexpr int SHM_MAX_DETS = 20;

struct ShmDetection {
    float    x1, y1, x2, y2, confidence;  // bounding box in model space
    uint32_t class_id;
    float    kps[17][3];  // COCO-17: x, y, visibility — model space
};

struct ShmPoseFrame {
    uint64_t     capture_ts_us;
    uint32_t     frame_w, frame_h, model_size;
    uint8_t      num_dets;
    uint8_t      _pad[3];
    ShmDetection dets[SHM_MAX_DETS];
};

// ─── Hand wire layout ─────────────────────────────────────────────────────────
// Mirrors the UDP v2h protocol; lm[i].x/y are crop-normalised [0, 1].
// Camera pixel coords: cam_x = crop_x + lm.x * crop_size.
static constexpr int SHM_MAX_HANDS = 2;

struct ShmHandLm  { float x, y, z; };

struct ShmHandDet {
    int32_t   crop_x, crop_y, crop_size;
    ShmHandLm lm[21];
};

struct ShmHandFrame {
    uint64_t   capture_ts_us;
    uint32_t   frame_w, frame_h;
    uint8_t    num_hands;
    uint8_t    _pad[3];
    ShmHandDet hands[SHM_MAX_HANDS];
};

// ─── Lock-free SPSC ring buffer ───────────────────────────────────────────────
// Cache-line layout (64 bytes each):
//   [0]   ABI guard: magic, abi_ver, frame_sz, queue_cap  (written once at init)
//   [64]  epoch: odd=resetting, even=ready  (bump on restart)
//   [128] head: consumer advances
//   [192] tail: producer advances
//   [256] slots[SHM_CAPACITY]
//
// push/pop use an odd/even epoch seqlock so the consumer can detect a concurrent
// producer reset and discard a partially-overwritten slot.

template <typename T>
struct ShmSpscQueue {
    // ABI guard — written once by shm_producer_open, never modified after.
    alignas(64) uint32_t magic{0};
    uint32_t             abi_ver{0};
    uint32_t             queue_sz{0};   // sizeof(ShmSpscQueue<T>) at producer compile time
    uint32_t             queue_cap{0};

    // epoch: ODD = producer is resetting; EVEN = data is valid.
    alignas(64) std::atomic<uint32_t> epoch{0};
    alignas(64) std::atomic<uint32_t> head{0};
    alignas(64) std::atomic<uint32_t> tail{0};
    T slots[SHM_CAPACITY];

    bool validate() const noexcept {
        return magic     == kShmMagic          &&
               abi_ver   == kShmAbiVer         &&
               queue_sz  == sizeof(*this)      &&  // both sides same struct size
               queue_cap == SHM_CAPACITY;
    }

    // Producer: returns false (frame dropped) if ring is full.
    bool push(const T& item) noexcept {
        const uint32_t t    = tail.load(std::memory_order_relaxed);
        const uint32_t next = (t + 1u) & (SHM_CAPACITY - 1u);
        if (next == head.load(std::memory_order_acquire)) return false;
        slots[t] = item;
        tail.store(next, std::memory_order_release);
        return true;
    }

    // Consumer: returns false if ring is empty or producer is resetting.
    // Uses epoch seqlock: odd epoch means producer is resetting — abort.
    // On epoch mismatch after slot copy, return false WITHOUT advancing head.
    // The producer has already reset head=0; writing h+1 here would corrupt
    // the freshly-reset queue.  The caller must remap on the next epoch check.
    bool pop(T& item) noexcept {
        const uint32_t ep1 = epoch.load(std::memory_order_acquire);
        if (ep1 & 1u) return false;  // producer resetting

        const uint32_t h = head.load(std::memory_order_relaxed);
        if (h == tail.load(std::memory_order_acquire)) return false;

        item = slots[h];
        // Fence ensures the slot copy completes before we re-read epoch.
        std::atomic_thread_fence(std::memory_order_acquire);
        if (epoch.load(std::memory_order_relaxed) != ep1) {
            // Epoch changed mid-copy: discard item.  Do NOT touch head —
            // producer reset it to 0; any write here corrupts the new queue.
            return false;
        }
        head.store((h + 1u) & (SHM_CAPACITY - 1u), std::memory_order_release);
        return true;
    }
};

using ShmPoseQueue = ShmSpscQueue<ShmPoseFrame>;
using ShmHandQueue = ShmSpscQueue<ShmHandFrame>;

// ─── SHM object names ─────────────────────────────────────────────────────────
static constexpr const char* kPoseShmName = "/rzv2h_pose";
static constexpr const char* kHandShmName = "/rzv2h_hand";

// ─── Lifecycle helpers ────────────────────────────────────────────────────────

// Producer: open-or-create WITHOUT O_TRUNC so any existing consumer mmap stays
// valid (no SIGBUS window).  Reset the ring in-place using an odd/even epoch
// handshake so consumers can detect the restart.
// Returns nullptr on error.  Whether the caller treats failure as fatal is
// controlled by RZV_SHM_REQUIRED in /etc/default/custom_xrce_agent.
template <typename T>
inline T* shm_producer_open(const char* name) {
    const int fd = ::shm_open(name, O_CREAT | O_RDWR, 0666);
    if (fd < 0) return nullptr;
    // Only extend, never shrink: shrinking a file that a consumer still has
    // mmap'd would leave the consumer's extra pages as SIGBUS traps.
    // If the existing object is larger (stale ABI), leave it alone; the
    // consumer's validate() will catch the size mismatch via queue_sz.
    struct ::stat sb{};
    const off_t needed = static_cast<off_t>(sizeof(T));
    if (::fstat(fd, &sb) != 0 || sb.st_size < needed) {
        if (::ftruncate(fd, needed) != 0) {
            ::close(fd);
            return nullptr;
        }
    }
    void* p = ::mmap(nullptr, sizeof(T), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    ::close(fd);
    if (p == MAP_FAILED) return nullptr;

    auto* q = static_cast<T*>(p);

    // Step 1: set epoch ODD → signals live consumers "resetting in progress".
    const uint32_t old_ep = q->epoch.load(std::memory_order_relaxed);
    const uint32_t odd_ep = old_ep | 1u;
    q->epoch.store(odd_ep, std::memory_order_release);

    // Step 2: reset ring contents (safe — consumers see odd epoch and skip).
    std::memset(q->slots, 0, sizeof(q->slots));
    q->head.store(0, std::memory_order_relaxed);
    q->tail.store(0, std::memory_order_relaxed);

    // Step 3: write ABI guard (static identity fields).
    q->magic     = kShmMagic;
    q->abi_ver   = kShmAbiVer;
    q->queue_sz  = static_cast<uint32_t>(sizeof(T));  // T = ShmSpscQueue<SlotType>
    q->queue_cap = SHM_CAPACITY;

    // Step 4: set epoch EVEN → "ready".  Consumers now see a valid state.
    q->epoch.store(odd_ep + 1u, std::memory_order_release);

    return q;
}

// Reason returned by shm_consumer_open when it returns nullptr.
enum class ShmOpenErr : uint8_t {
    ok           = 0,  // success
    not_ready    = 1,  // producer not yet started / still initialising
    abi_mismatch = 2,  // magic/abi_ver/queue_sz wrong — stale binary
};

// Guard fields captured before munmap so the caller can log what was found.
// Populated only when shm_consumer_open returns abi_mismatch.
struct ShmGuardSnapshot {
    uint32_t magic{0};
    uint32_t abi_ver{0};
    uint32_t queue_sz{0};
    uint32_t queue_cap{0};
};

// Consumer: open existing object; validate ABI; report reason via err.
// Optional snap receives the raw guard fields before munmap (abi_mismatch only).
// Returns nullptr on failure with err set to not_ready or abi_mismatch.
//
// not_ready conditions (all safe to retry):
//   • shm_open fails (producer not yet created the object)
//   • fstat: object smaller than sizeof(T) (producer is still ftruncating)
//   • mmap fails
//   • magic == 0 (producer opened but hasn't written ABI guard yet)
//   • epoch is odd (producer is mid-reset)
//
// abi_mismatch: magic is non-zero but validate() fails — stale binary deployed.
template <typename T>
inline T* shm_consumer_open(const char* name, ShmOpenErr& err,
                             ShmGuardSnapshot* snap = nullptr) noexcept {
    err = ShmOpenErr::not_ready;
    const int fd = ::shm_open(name, O_RDWR, 0);
    if (fd < 0) return nullptr;

    // Guard against SIGBUS: a too-small object (size 0 or producer still in
    // ftruncate) would mmap successfully but accessing bytes past st_size
    // raises SIGBUS.  Return not_ready so the caller retries.
    struct ::stat sb{};
    if (::fstat(fd, &sb) != 0 ||
        static_cast<size_t>(sb.st_size) < sizeof(T)) {
        ::close(fd);
        return nullptr;  // not_ready — producer is still extending the object
    }

    void* p = ::mmap(nullptr, sizeof(T), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    ::close(fd);
    if (p == MAP_FAILED) return nullptr;
    auto* q = static_cast<T*>(p);

    // Distinguish "producer still initialising" from "stale binary":
    //   magic == 0  → producer opened the object but hasn't written the ABI
    //                 guard yet (window between shm_open and epoch-even write).
    //   epoch odd   → producer is mid-reset handshake.
    // Both are transient races; return not_ready so the caller retries.
    if (q->magic == 0 ||
        (q->epoch.load(std::memory_order_acquire) & 1u)) {
        ::munmap(p, sizeof(T));
        return nullptr;  // not_ready
    }

    if (!q->validate()) {
        // Capture guard fields before munmap so the caller can log what was
        // actually found in the SHM object (they become inaccessible after unmap).
        if (snap) {
            snap->magic     = q->magic;
            snap->abi_ver   = q->abi_ver;
            snap->queue_sz  = q->queue_sz;
            snap->queue_cap = q->queue_cap;
        }
        ::munmap(p, sizeof(T));
        err = ShmOpenErr::abi_mismatch;
        return nullptr;
    }
    err = ShmOpenErr::ok;
    return q;
}

// Convenience overload that discards the error reason.
template <typename T>
inline T* shm_consumer_open(const char* name) noexcept {
    ShmOpenErr err;
    return shm_consumer_open<T>(name, err);
}

// Producer shutdown: unmap only.  The SHM name is intentionally NOT unlinked so
// the consumer can remap after the producer restarts without re-creating the
// object.  The kernel reclaims physical pages when all mappings close; the name
// persists in /dev/shm until the next reboot or an explicit shm_unlink call.
template <typename T>
inline void shm_producer_close(T* p) {
    if (p) ::munmap(p, sizeof(T));
}

// Consumer: unmap only — producer owns the name.
template <typename T>
inline void shm_consumer_close(T* p) {
    if (p) ::munmap(p, sizeof(T));
}

}  // namespace rzv2h_shm
