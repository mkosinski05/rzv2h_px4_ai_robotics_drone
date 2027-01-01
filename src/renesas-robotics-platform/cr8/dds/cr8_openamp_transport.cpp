// cr8_openamp_transport.cpp — platform CR8 Micro-XRCE-DDS-Client custom transport
// (Phase B1, docs/cr8-dds-client-move-plan.md design rev2).
//
// Moved from the WL product repo; every product-specific value/behavior now enters
// through the ONE versioned config seam cr8_dds_product_config() (B0):
//   - OpenAMP providers get_rpmsg_device()/get_platform() — the vdev OWNER stays
//     product-side; product bring-up (init_system etc.) lives inside the
//     product's provider, not here.
//   - endpoint policy (name/local addr) — contract-pinned product values.
//   - ingress_reset / session_first_sample_reset — product reconnect semantics,
//     invoked on every transport open() (reconnect path), see open() note.
//
// Architecture: the CA55 agent creates ONE vdev (vdev 0) as MASTER and waits for
// CR8 to advertise endpoints on it. The product's vdev owner creates vdev 0 as
// SLAVE and publishes it via its provider. This transport creates the UXRCE
// endpoint (cfg->endpoint_name) on that SAME shared vdev — never a separate vdev.
//
// Teardown ordering contract (the product vdev owner MUST follow):
//   1. publish NULL from its provider (so a racing init re-fetches NULL)
//   2. cr8_dds_transport_on_vdev_teardown()  — destroy the endpoint while the
//      vdev is STILL valid
//   3. release the vdev
// This is an EXPLICIT export, not a config callback — the order is
// gated product-side (static sequence gate on the vdev-owner source).

#include "cr8_openamp_transport.h"
#include "cr8_dds_product_config.h"

#include <string.h>
#include <stdio.h>

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

extern "C" {
#include "platform_info.h"
#include "openamp/rpmsg.h"
#include "openamp/virtio.h"
}

// ── Configuration ─────────────────────────────────────────────────────────────
#define RX_BUFFER_SIZE  2048U
#define RX_BUFFER_COUNT 16U

// B1: RX wakeup mode for the DDS transport read path.
//   0 (default, production) = pure ISR: block on s_rx_sem only, no polling. The CA55
//        agent's RPC rdev (comm_core 2) kicks MHU MSG ch3 = CR8's ISR channel, so the
//        doorbell reaches us and the ISR signals s_rx_sem. HW-validated 2026-05-30:
//        with =0, DDS establishes (positive, -c 2) and STALLS on a wrong channel
//        (negative, -c 3) — proving the ISR is the real RX path and the old poll was
//        dead code.
//   1 (lab diagnostic only) = also platform_poll() the vring between sem waits, as a
//        fast escape hatch if an IRQ-routing regression is suspected. NOTE the poll
//        runs before the sem wait so it "steals" frames (inflating the fallback ratio)
//        even when the ISR works — do not read =1's fallback count as proof of need.
#ifndef CR8_OPENAMP_RX_POLL_FALLBACK
#define CR8_OPENAMP_RX_POLL_FALLBACK 0
#endif

// ── Ring buffer ───────────────────────────────────────────────────────────────
struct RxSlot {
    uint8_t  data[RX_BUFFER_SIZE];
    uint16_t length;
    volatile bool occupied;
};

static RxSlot           s_ring[RX_BUFFER_COUNT];
static volatile uint32_t s_write_idx = 0U;
static volatile uint32_t s_read_idx  = 0U;
static volatile uint32_t s_drops     = 0U;

// Diagnostics for the (now diagnostic-only, =1) platform_poll() path.
// g_openamp_poll_fallback_count = frames surfaced by the manual poll instead of the
// ISR; g_openamp_rx_total_count = all frames received. In production (=0) the poll is
// compiled out so the fallback count stays 0 and RX rides the ISR. These remain
// exposed (non-static) for the =1 lab-diagnostic build's metrics path.
volatile uint32_t g_openamp_poll_fallback_count = 0U;
volatile uint32_t g_openamp_rx_total_count      = 0U;

static SemaphoreHandle_t s_rx_sem        = NULL;
static StaticSemaphore_t s_rx_sem_buf;

// ── Product config (B1 seam) ──────────────────────────────────────────────────
// Acquired once on first transport init. A NULL config (the platform weak default
// — DDS disabled) or a version mismatch refuses the transport: the fw gate
// (tools/check-dds-config-binding.sh) fails such a build before it ships.
static const cr8_dds_product_config_t *s_cfg = NULL;

static const cr8_dds_product_config_t *transport_cfg(void)
{
    if (!s_cfg) {
        const cr8_dds_product_config_t *cfg = cr8_dds_product_config();
        if (!cfg) {
            printf("[DDS-T] no product config (weak default) — transport disabled\n");
            return NULL;
        }
        if (cfg->version != CR8_DDS_PRODUCT_CONFIG_VERSION) {
            printf("[DDS-T] product config version %lu != engine %lu — refusing\n",
                   (unsigned long)cfg->version,
                   (unsigned long)CR8_DDS_PRODUCT_CONFIG_VERSION);
            return NULL;
        }
        s_cfg = cfg;
    }
    return s_cfg;
}

// ── OpenAMP state ─────────────────────────────────────────────────────────────
static bool                 s_bound        = false;
static struct rpmsg_device *s_rdev_uxrce   = NULL;
static struct rpmsg_endpoint s_ept_uxrce;
// True while s_ept_uxrce is registered in the OpenAMP endpoint list. Guards
// against destroying twice and against memset-ing a still-registered endpoint
// (use-after-logical-destroy). Only mutate under taskENTER_CRITICAL.
static bool                 s_ept_created  = false;

static volatile bool s_unbind_requested = false;

// Destroy the UXRCE endpoint if it is currently registered. Safe to call from
// task context. Caller must ensure no concurrent rpmsg_send on this endpoint.
// Owner-only: the caller that atomically claims s_ept_created (flips true→false)
// is the sole owner of the destroy + memset. A racing caller observes created==false
// and returns WITHOUT touching s_ept_uxrce — so two callers can never destroy or
// memset the same endpoint object concurrently.
static void destroy_ept_if_created(void)
{
    taskENTER_CRITICAL();
    bool created = s_ept_created;
    s_ept_created = false;
    taskEXIT_CRITICAL();
    if (!created) {
        return;   // another caller owns (or already did) the destroy; do not touch
    }
    rpmsg_destroy_ept(&s_ept_uxrce);       // removes from OpenAMP endpoint list
    memset(&s_ept_uxrce, 0, sizeof(s_ept_uxrce));
}

// ── ISR-safe CPSR mode check ──────────────────────────────────────────────────
static bool in_isr_context(void)
{
    uint32_t cpsr;
    __asm volatile("MRS %0, CPSR" : "=r"(cpsr));
    const uint32_t mode = cpsr & 0x1FU;
    return (mode != 0x1FU) && (mode != 0x10U); // not System/User mode
}

// ── Semaphore signal (ISR-safe) ───────────────────────────────────────────────
static void signal_rx_sem(void)
{
    if (!s_rx_sem) return;
    if (in_isr_context()) {
        BaseType_t woken = pdFALSE;
        xSemaphoreGiveFromISR(s_rx_sem, &woken);
        portYIELD_FROM_ISR(woken);
    } else {
        xSemaphoreGive(s_rx_sem);
    }
}

// ── OpenAMP callbacks ─────────────────────────────────────────────────────────
static void uxrce_unbind_cb(struct rpmsg_endpoint *ept)
{
    (void)ept;
    printf("[DDS-T] endpoint unbound\n");
    // Remote (CA55) destroyed the service. Per OpenAMP convention the unbind
    // callback owns destroying the endpoint; do it here while the rdev is still
    // valid so the endpoint is properly removed from the OpenAMP list (avoids the
    // DDS task later memset-ing a still-registered endpoint).
    s_bound = false;
    s_unbind_requested = true;
    destroy_ept_if_created();
    signal_rx_sem(); // unblock any pending read
}

static int uxrce_endpoint_cb(struct rpmsg_endpoint *ept, void *data,
                              size_t len, uint32_t src, void *priv)
{
    (void)priv;
    /* OpenAMP does not auto-update dest_addr on receive. Track CA55's actual
     * source address authoritatively: whenever we receive anything, point our
     * dest_addr at the sender. We pre-seed dest_addr at endpoint creation so the
     * very first CREATE_SESSION can be sent before any ping arrives; this keeps
     * it correct if CA55 ever lands on another addr. */
    if (ept && src != RPMSG_ADDR_ANY && ept->dest_addr != src) {
        ept->dest_addr = src;
        printf("[DDS-T] dest_addr set from CA55: 0x%lx\n", (unsigned long)src);
    }
    /* Ignore 1-byte ping messages; only pass real DDS frames. */
    if (len > 1) {
        cr8_uxrce_msg_received(data, len);
    }
    return 0;
}

// Note: no NS-bind callback here. The endpoint is created explicitly via
// rpmsg_create_ept() on the shared vdev 0 (created by the product's vdev owner),
// so the name-service bind path used when creating a dedicated vdev is unused.

// ── Public: message received from OpenAMP ────────────────────────────────────
bool cr8_uxrce_msg_received(const void *data, size_t len)
{
    if (!data || len == 0U || len > RX_BUFFER_SIZE) return false;

    g_openamp_rx_total_count++;  // denominator for the poll-fallback ratio

    // Slot reservation: check + claim index atomically under critical section.
    // On single-core Cortex-R8, this callback runs in ISR context (taskENTER_CRITICAL
    // disables IRQs, so a concurrent call cannot arrive while we hold the section).
    // We claim the write index FIRST, then copy outside the critical section.
    // The reader checks BOTH occupied=true AND length>0 before consuming, ensuring
    // it never sees a slot marked reserved but not yet written (length==0).
    taskENTER_CRITICAL();
    uint32_t ws = s_write_idx % RX_BUFFER_COUNT;
    if (s_ring[ws].occupied) {
        s_drops++;
        taskEXIT_CRITICAL();
        return false;
    }
    // Reserve: mark occupied=true, length=0 ("writing in progress"), advance index.
    // Reader guard: reader only consumes slots where length > 0.
    s_ring[ws].occupied = true;
    s_ring[ws].length   = 0U;   // "writing" sentinel; reader skips until > 0
    s_write_idx++;
    taskEXIT_CRITICAL();

    // Copy data outside critical section (bounded, ISR cannot re-enter on single-core).
    memcpy(s_ring[ws].data, data, len);
    // Publish length last: this is the "ready" signal for the reader.
    s_ring[ws].length = (uint16_t)len;

    signal_rx_sem();
    return true;
}

// ── Transport init ────────────────────────────────────────────────────────────
bool cr8_dds_transport_init(void)
{
    const cr8_dds_product_config_t *cfg = transport_cfg();
    if (!cfg || !cfg->get_rpmsg_device || !cfg->endpoint_name) {
        printf("[DDS-T] product config incomplete (provider/endpoint missing)\n");
        return false;
    }

    if (!s_rx_sem)
        s_rx_sem = xSemaphoreCreateBinaryStatic(&s_rx_sem_buf);

    /* ALWAYS re-fetch the current vdev0 from the product provider, never reuse a
     * stale cached s_rdev_uxrce. The vdev owner publishes NULL before tearing the
     * vdev down (reconnect), so re-fetching here means we get NULL → retry during
     * the teardown window instead of binding onto an about-to-be-released vdev.
     * (TOCTOU fix.) CA55 creates ONE vdev0 MASTER expecting both the
     * RPC service and the UXRCE service on it — never a separate vdev. Product
     * OpenAMP bring-up (e.g. init_system) is the provider's job, done at most once
     * inside it (B1: provider boundary). */
    s_rdev_uxrce = cfg->get_rpmsg_device();
    if (!s_rdev_uxrce) {
        printf("[DDS-T] vdev 0 not ready yet — vdev owner not initialized\n");
        return false;  /* the DDS client task will retry */
    }

    // Reset ring buffer. Do NOT mark s_bound yet — only after the endpoint is
    // successfully created and dest_addr is seeded, so a create failure does not
    // leave a false "bound" state (the write path keys off s_bound).
    for (uint32_t i = 0; i < RX_BUFFER_COUNT; i++) {
        s_ring[i].occupied = false;
        s_ring[i].length   = 0U;
    }
    s_write_idx          = 0U;
    s_read_idx           = 0U;
    s_unbind_requested   = false;
    xSemaphoreTake(s_rx_sem, 0); // clear any stale signal

    int ret = rpmsg_create_ept(&s_ept_uxrce, s_rdev_uxrce,
                                cfg->endpoint_name,
                                cfg->endpoint_local_addr, RPMSG_ADDR_ANY,
                                uxrce_endpoint_cb, uxrce_unbind_cb);
    if (ret) {
        printf("[DDS-T] rpmsg_create_ept failed: %d\n", ret);
        return false;
    }
    taskENTER_CRITICAL();
    s_ept_created = true;   // mutate under critical, per the s_ept_created invariant
    taskEXIT_CRITICAL();
    /* Pre-seed dest_addr to the agent's deterministic UXRCE endpoint address
     * (config v2: endpoint_dest_addr — its OWN field, no longer conflated with
     * our local address). create_ept above leaves
     * dest_addr=RPMSG_ADDR_ANY (which is what triggers the one-shot NS announce).
     * But CA55 may bind via NS WITHOUT sending us a ping, so we can't rely on
     * learning dest_addr from an incoming ping — target the agent's fixed
     * address directly so the first CREATE_SESSION send succeeds.
     * uxrce_endpoint_cb still corrects dest_addr to CA55's real src on the
     * first received frame. */
    s_ept_uxrce.dest_addr = cfg->endpoint_dest_addr;
    s_bound = true;   // endpoint ready — only now is the transport usable
    printf("[DDS-T] endpoint '%s' created (addr=0x%lx, dest=0x%lx)\n",
           cfg->endpoint_name, (unsigned long)s_ept_uxrce.addr,
           (unsigned long)s_ept_uxrce.dest_addr);
    return true;
}

void cr8_dds_transport_unbind(void)
{
    s_unbind_requested = true;
    s_bound = false;
}

bool cr8_dds_transport_is_bound(void)
{
    return s_bound && !s_unbind_requested;
}

void cr8_dds_transport_on_vdev_teardown(void)
{
    /* Called by the vdev owner AFTER it publishes NULL from its provider but
     * BEFORE it releases the vdev, i.e. the provider already returns NULL (so a
     * racing DDS-client init re-fetches NULL → retry) yet this vdev is still
     * valid (so the endpoint can be cleanly destroyed). Mark the transport down
     * and NULL our own rdev copy BEFORE giving the semaphore, so when the
     * (possibly higher-priority) DDS client task wakes it observes
     * s_bound=false / s_rdev_uxrce=NULL. */
    s_bound            = false;
    s_unbind_requested = true;
    s_rdev_uxrce       = NULL;
    destroy_ept_if_created();          // rpmsg_destroy_ept via s_ept_uxrce.rdev (still valid)
    if (s_rx_sem) xSemaphoreGive(s_rx_sem);
}

void cr8_dds_transport_reset(void)
{
    /* Reconnect teardown from the DDS task side. Two cases:
     *  (a) CA55 sent an explicit unbind → uxrce_unbind_cb already destroyed the
     *      endpoint (s_ept_created=false); the vdev may still be valid.
     *  (b) the vdev owner tore the vdev down → it called
     *      cr8_dds_transport_on_vdev_teardown() first (endpoint destroyed,
     *      s_rdev_uxrce=NULL).
     * In both cases destroy_ept_if_created() is a safe no-op-or-destroy guarded
     * by s_ept_created, so we never memset a still-registered endpoint. Force
     * cr8_dds_transport_init() to re-fetch the fresh vdev and recreate. */
    destroy_ept_if_created();
    s_bound            = false;
    s_unbind_requested = false;
    s_rdev_uxrce       = NULL;
    if (s_rx_sem) xSemaphoreGive(s_rx_sem);
}

// ── uxrCustomTransport hooks ──────────────────────────────────────────────────
bool cr8_dds_transport_open(struct uxrCustomTransport *t)
{
    (void)t;
    // Transport must already be initialised via cr8_dds_transport_init(). Do NOT
    // revive a torn-down transport: if the endpoint/vdev were destroyed (e.g. a
    // vdev teardown raced in between init and this open()), fail so the DDS
    // task re-establishes rather than marking a destroyed endpoint as bound.
    // open() does NOT publish "usable" — init() is the sole place that sets
    // s_bound (only after rpmsg_create_ept + dest seed).
    if (!s_rdev_uxrce || !s_ept_created || s_unbind_requested) {
        printf("[DDS-T] open rejected (rdev=%p ept_created=%d unbind=%d)\n",
               (void *)s_rdev_uxrce, (int)s_ept_created, (int)s_unbind_requested);
        return false;
    }
    // Re-reset ring on each session open (reconnect path).
    taskENTER_CRITICAL();
    for (uint32_t i = 0; i < RX_BUFFER_COUNT; i++) {
        s_ring[i].occupied = false;
        s_ring[i].length   = 0U;
    }
    s_write_idx        = 0U;
    s_read_idx         = 0U;
    taskEXIT_CRITICAL();
    if (s_rx_sem) xSemaphoreTake(s_rx_sem, 0);
    // Product reconnect semantics (B1 seam, order preserved from the WL original):
    // ingress_reset() FIRST — prevents BACKWARD rejection in the product's ingress
    // decision tree; session_first_sample_reset() SECOND — ensures the first sample
    // after reconnect is absorbed (not treated as a new jump edge), matching the
    // product's suppress-first-sample contract.
    if (s_cfg && s_cfg->ingress_reset) s_cfg->ingress_reset();
    if (s_cfg && s_cfg->session_first_sample_reset) s_cfg->session_first_sample_reset();
    printf("[DDS-T] transport opened\n");
    return true;
}

bool cr8_dds_transport_close(struct uxrCustomTransport *t)
{
    (void)t;
    printf("[DDS-T] transport closed\n");
    return true;
}

size_t cr8_dds_transport_write(struct uxrCustomTransport *t,
                                const uint8_t *buf, size_t len, uint8_t *err)
{
    (void)t;
    if (!s_bound || s_unbind_requested || !s_rdev_uxrce) {
        *err = 1U;
        return 0U;
    }
    // No shared transport lock today: although this endpoint lives on the SHARED
    // vdev 0 (RPC + UXRCE), DDS mode has no CR8-side RPC/file-I/O sender, so
    // the DDS client task is the only writer on vdev 0. If any other endpoint
    // sender is ever enabled on vdev 0 (e.g. CR8-initiated RPC), add a transport
    // mutex around rpmsg_trysend here (mirror the drone's transport lock).
    int rc = rpmsg_trysend(&s_ept_uxrce, (void *)buf, (int)len);
    if (rc == RPMSG_ERR_NO_BUFF) {
        // Vring TX full — wait 2 ms and retry once.
        vTaskDelay(pdMS_TO_TICKS(2U));
        rc = rpmsg_trysend(&s_ept_uxrce, (void *)buf, (int)len);
    }

    if (rc < 0) { *err = 1U; return 0U; }
    *err = 0U;
    return len;
}

size_t cr8_dds_transport_read(struct uxrCustomTransport *t,
                               uint8_t *buf, size_t len,
                               int timeout_ms, uint8_t *err)
{
    (void)t;
    if (!s_bound && !s_unbind_requested) { *err = 1U; return 0U; }

    // B1: RX wakeup. Production (=0, default) blocks on s_rx_sem for the whole timeout
    // — pure ISR-driven RX (the MHU doorbell reaches CR8's ISR; HW-validated). The
    // =1 lab-diagnostic path also slices the timeout into short POLL_SLICE chunks and
    // platform_poll()s the vring between sem waits, as an escape hatch for debugging a
    // suspected IRQ-routing regression.
#if CR8_OPENAMP_RX_POLL_FALLBACK
    TickType_t POLL_SLICE = pdMS_TO_TICKS(2);
    if (POLL_SLICE == 0U) POLL_SLICE = 1U;   // low tick-rate guard
#endif

    TickType_t wait;
    if (timeout_ms < 0) {
#if CR8_OPENAMP_RX_POLL_FALLBACK
        wait = POLL_SLICE;            // block-forever: keep polling forever
#else
        wait = portMAX_DELAY;         // block-forever: pure ISR wakeup
#endif
    } else if (timeout_ms == 0) {
        wait = 0U;                    // non-blocking: single check, no wait
    } else {
        TickType_t total = pdMS_TO_TICKS((uint32_t)timeout_ms);
        if (total == 0U) total = 1U;
#if CR8_OPENAMP_RX_POLL_FALLBACK
        wait = (total < POLL_SLICE) ? total : POLL_SLICE;
#else
        wait = total;                 // pure ISR: wait the full timeout on the sem
#endif
    }

    TickType_t remaining = (timeout_ms > 0) ? pdMS_TO_TICKS((uint32_t)timeout_ms)
                                            : 0U;
    if (timeout_ms > 0 && remaining == 0U) remaining = 1U;

#if CR8_OPENAMP_RX_POLL_FALLBACK
    void *platform = (s_cfg && s_cfg->get_platform) ? s_cfg->get_platform() : NULL;
#endif

    for (;;) {
        uint32_t rs = s_read_idx % RX_BUFFER_COUNT;
        // Check both occupied (reserved) AND length > 0 (fully written).
        if (s_ring[rs].occupied && s_ring[rs].length > 0U) break;

        if (s_unbind_requested) { *err = 1U; return 0U; }

#if CR8_OPENAMP_RX_POLL_FALLBACK
        // Manually drain the vring in case CA55's kick landed on the wrong IPI
        // channel and our ISR never gave the semaphore. Legacy fallback — see
        // g_openamp_poll_fallback_count. A correctly-wired IRQ path makes this
        // a no-op (the ISR already signalled s_rx_sem).
        if (platform) platform_poll(platform);

        rs = s_read_idx % RX_BUFFER_COUNT;
        if (s_ring[rs].occupied && s_ring[rs].length > 0U) {
            // The manual poll surfaced this frame, not the ISR → count the
            // fallback so we can verify the IRQ path once it is fixed.
            g_openamp_poll_fallback_count++;
            break;
        }
#endif

        if (xSemaphoreTake(s_rx_sem, wait) != pdTRUE) {
            rs = s_read_idx % RX_BUFFER_COUNT;
            if (s_ring[rs].occupied && s_ring[rs].length > 0U) break;

            if (timeout_ms == 0) { *err = 0U; return 0U; } // non-blocking
            if (timeout_ms > 0) {
                remaining = (remaining > wait) ? (remaining - wait) : 0U;
                if (remaining == 0U) { *err = 0U; return 0U; } // real timeout
                if (remaining < wait) wait = remaining;
            }
            // else: block-forever — loop again and keep polling.
        }
    }

    uint32_t rs = s_read_idx % RX_BUFFER_COUNT;

    // Partial-read check: XRCE framing requires the full message.
    // Silently truncating partial data is corruption; drop the slot with a counter.
    if (s_ring[rs].length > (uint16_t)len) {
        s_drops++;
        taskENTER_CRITICAL();
        s_ring[rs].occupied = false;
        s_ring[rs].length   = 0U;
        s_read_idx++;
        taskEXIT_CRITICAL();
        *err = 1U; // caller (XRCE session) will retry/reconnect
        return 0U;
    }

    size_t cplen = (size_t)s_ring[rs].length;
    memcpy(buf, s_ring[rs].data, cplen);

    taskENTER_CRITICAL();
    s_ring[rs].occupied = false;
    s_ring[rs].length   = 0U;
    s_read_idx++;
    taskEXIT_CRITICAL();

    *err = 0U;
    return cplen;
}
