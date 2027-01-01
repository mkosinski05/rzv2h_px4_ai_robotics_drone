// cr8_dds_session_engine.cpp — generic Micro-XRCE-DDS-Client session engine
// (Phase B2 design rev2; moved/generalized from the WL cr8_dds_session.cpp).
//
// Product specifics enter ONLY through cr8_dds_product_config() v2 (validated
// fail-closed at task entry). The data-plane adapter (CDR deserialize + sink),
// reset semantics and the entity XML/table are product policy; the engine owns
// the XRCE session lifecycle, the reliable streams, the entity-creation loop
// (array order, parent chain by handle, RAW XRCE object ids from the table) and
// the reconnect loop.
//
// G1 evidence (retained from the WL original): dds_client_task_fn exclusively
// calls uxr_run_session_timeout(); the eProsima client invokes on-topic
// callbacks only inside that call while the session lock is held. Therefore
// the product adapter callback is task-context and single-threaded.

#include "cr8_dds_session_engine.h"
#include "cr8_dds_product_config.h"
#include "cr8_dds_config_validate.h"
#include "cr8_openamp_transport.h"

#include <uxr/client/client.h>
#include <uxr/client/profile/transport/custom/custom_transport.h>
#include <ucdr/microcdr.h>

#include <string.h>
#include <stdio.h>
#include <time.h>

#include "FreeRTOS.h"
#include "task.h"

// Stub: uxr_nanos() in the client uses clock_gettime(CLOCK_REALTIME).
// Products that do not compile a POSIX clock get this minimal FreeRTOS-tick
// implementation; products WITH a POSIX clock provide the strong symbol and
// win (nm gate observes W vs T per product). At a 1 kHz tick
// the resolution is 1 ms — sufficient for XRCE keep-alive/timeout logic.
extern "C" int clock_gettime(clockid_t clk_id, struct timespec *tp) __attribute__((weak));
extern "C" int clock_gettime(clockid_t clk_id, struct timespec *tp)
{
    (void)clk_id;
    if (!tp) return -1;
    uint32_t ticks_ms = (uint32_t)xTaskGetTickCount();
    tp->tv_sec  = (time_t)(ticks_ms / 1000U);
    tp->tv_nsec = (long)((ticks_ms % 1000U) * 1000000UL);
    return 0;
}

// Entity-creation status wait budget, SHARED across all table rows (B3,
// configurable). Build-time override per product (-D...); promote to a
// config v3 field when a 2nd consumer needs per-product runtime values — a v2
// layout change for one knob is not worth the churn before then.
#ifndef CR8_DDS_ENTITY_STATUS_TIMEOUT_MS
#define CR8_DDS_ENTITY_STATUS_TIMEOUT_MS 3000
#endif

// OpenAMP poll-fallback diagnostics (defined in cr8_openamp_transport.cpp).
extern volatile uint32_t g_openamp_poll_fallback_count;
extern volatile uint32_t g_openamp_rx_total_count;

// ── Engine state (static — no heap) ──────────────────────────────────────────
static const cr8_dds_product_config_t *s_cfg = NULL;

static uxrCustomTransport  s_transport;
static uxrSession          s_session;
static uxrStreamId         s_out_rel;
static uxrStreamId         s_in_rel;

// Created object ids, row-indexed (parent lookup + reader request_data).
static uxrObjectId s_obj[CR8_DDS_MAX_ENTITIES];

// ── kind mapping ──────────────────────────────────────────────────────────────
static uint8_t uxr_kind(uint8_t kind)
{
    switch (kind) {
    case CR8_DDS_ENTITY_PARTICIPANT: return UXR_PARTICIPANT_ID;
    case CR8_DDS_ENTITY_TOPIC:       return UXR_TOPIC_ID;
    case CR8_DDS_ENTITY_SUBSCRIBER:  return UXR_SUBSCRIBER_ID;
    case CR8_DDS_ENTITY_DATAREADER:  return UXR_DATAREADER_ID;
    case CR8_DDS_ENTITY_PUBLISHER:   return UXR_PUBLISHER_ID;
    default:                         return UXR_DATAWRITER_ID;
    }
}

// Row index of an EARLIER row by handle (validation guarantees existence).
static int row_by_handle(uint16_t handle, size_t before)
{
    for (size_t j = 0; j < before; ++j) {
        if (s_cfg->entities[j].handle == handle) return (int)j;
    }
    return -1;
}

// ── on_topic trampoline (fires inside uxr_run_session_timeout — task context) ─
// The adapter receives the LOGICAL entity HANDLE (the
// engine demuxes uxrObjectId -> table row here), not the raw XRCE id — so a
// multi-reader product demuxes by its own handles. Validation guarantees
// (kind, object_id) uniqueness, making this mapping unambiguous. An unmatched
// delivery (cannot happen for table-created readers) passes handle 0.
static void engine_on_topic(uxrSession *session, uxrObjectId obj_id,
                             uint16_t req_id, uxrStreamId stream_id,
                             struct ucdrBuffer *ub, uint16_t len,
                             void *args)
{
    (void)session; (void)req_id; (void)stream_id; (void)args;
    if (s_cfg->metrics_on_sample) {
        s_cfg->metrics_on_sample((uint32_t)len);
    }
    uint16_t handle = 0u;
    for (size_t i = 0; i < s_cfg->entity_count; ++i) {
        if (s_obj[i].id == obj_id.id && s_obj[i].type == obj_id.type) {
            handle = s_cfg->entities[i].handle;
            break;
        }
    }
    // B3 policy: an UNMATCHED delivery is DROPPED, not passed to
    // the adapter with a fake handle — it cannot come from a table-created reader,
    // so handing it to product code invites misinterpretation. Counted + logged
    // rate-limited (first + every 100th) so a systematic mismatch is visible.
    if (handle == 0u) {
        static uint32_t s_unmatched = 0u;
        ++s_unmatched;
        if (s_unmatched == 1u || (s_unmatched % 100u) == 0u) {
            printf("[DDS] DROP unmatched delivery #%lu (obj id=0x%x type=0x%x)\n",
                   (unsigned long)s_unmatched, obj_id.id, obj_id.type);
        }
        return;
    }
    // ub is the LIVE CDR buffer (endianness preserved) — valid only for the
    // duration of this call; the adapter must not store it (config contract).
    s_cfg->on_topic_data(handle, ub, len);
}

// ── One-time init ─────────────────────────────────────────────────────────────
void cr8_dds_session_init(void)
{
    // Transport struct init only — actual vdev connection happens inside
    // cr8_dds_transport_init() which blocks until the agent side is ready.
    uxr_set_custom_transport_callbacks(
        &s_transport, /*framing=*/false,
        cr8_dds_transport_open,
        cr8_dds_transport_close,
        cr8_dds_transport_write,
        cr8_dds_transport_read);
}

// ── Session establishment (engine generalization of the WL flow) ──────────────
static bool dds_establish_session(void)
{
    printf("[DDS] Waiting for transport (shared vdev / %s)...\n", s_cfg->endpoint_name);
    while (!cr8_dds_transport_init()) {
        printf("[DDS] transport init retry...\n");
        vTaskDelay(pdMS_TO_TICKS(1000U));
    }
    printf("[DDS] transport ready\n");

    // Wire the uxrCommunication interface (comm.send_msg/recv_msg/instance/mtu).
    // uxr_set_custom_transport_callbacks() only stored open/close/write/read; the
    // comm.* pointers stay NULL until uxr_init_custom_transport() runs. Skipping
    // this leaves comm.send_msg == NULL → jump to 0x0 inside uxr_create_session.
    while (!uxr_init_custom_transport(&s_transport, NULL)) {
        printf("[DDS] custom transport init failed, retry...\n");
        vTaskDelay(pdMS_TO_TICKS(1000U));
        if (!cr8_dds_transport_is_bound()) return false;
    }

    uxr_init_session(&s_session, &s_transport.comm, s_cfg->session_key);
    uxr_set_topic_callback(&s_session, engine_on_topic, NULL);

    while (uxr_create_session(&s_session) != true) {
        printf("[DDS] create_session failed, retry...\n");
        vTaskDelay(pdMS_TO_TICKS(1000U));
        if (!cr8_dds_transport_is_bound()) return false;  // link dropped → re-establish
    }
    printf("[DDS] session created\n");

    s_out_rel = uxr_create_output_reliable_stream(
        &s_session, s_cfg->out_reliable_buf, s_cfg->out_reliable_len,
        s_cfg->reliable_history);
    s_in_rel  = uxr_create_input_reliable_stream(
        &s_session, s_cfg->in_reliable_buf,  s_cfg->in_reliable_len,
        s_cfg->reliable_history);

    // Entity creation from the product table: array order, parent chain by
    // handle, RAW XRCE object ids from the table (parity with pre-B2 products).
    // Hard-fail/retry loop (not continue-on-timeout), as before.
    const size_t n = s_cfg->entity_count;
    bool entities_ready = false;
    while (!entities_ready) {
        uint16_t req[CR8_DDS_MAX_ENTITIES];
        uint8_t  status[CR8_DDS_MAX_ENTITIES] = {};

        for (size_t i = 0; i < n; ++i) {
            const cr8_dds_entity_t *e = &s_cfg->entities[i];
            s_obj[i] = uxr_object_id(e->object_id, uxr_kind(e->kind));
            const int p = (e->kind == CR8_DDS_ENTITY_PARTICIPANT)
                              ? -1 : row_by_handle(e->parent_handle, i);

            switch (e->kind) {
            case CR8_DDS_ENTITY_PARTICIPANT:
                req[i] = uxr_buffer_create_participant_xml(&s_session, s_out_rel,
                             s_obj[i], s_cfg->domain_id, e->xml, UXR_REPLACE);
                break;
            case CR8_DDS_ENTITY_TOPIC:
                req[i] = uxr_buffer_create_topic_xml(&s_session, s_out_rel,
                             s_obj[i], s_obj[p], e->xml, UXR_REPLACE);
                break;
            case CR8_DDS_ENTITY_SUBSCRIBER:
                req[i] = uxr_buffer_create_subscriber_xml(&s_session, s_out_rel,
                             s_obj[i], s_obj[p], e->xml, UXR_REPLACE);
                break;
            case CR8_DDS_ENTITY_DATAREADER:
                req[i] = uxr_buffer_create_datareader_xml(&s_session, s_out_rel,
                             s_obj[i], s_obj[p], e->xml, UXR_REPLACE);
                break;
            case CR8_DDS_ENTITY_PUBLISHER:
                req[i] = uxr_buffer_create_publisher_xml(&s_session, s_out_rel,
                             s_obj[i], s_obj[p], e->xml, UXR_REPLACE);
                break;
            default: /* CR8_DDS_ENTITY_DATAWRITER */
                req[i] = uxr_buffer_create_datawriter_xml(&s_session, s_out_rel,
                             s_obj[i], s_obj[p], e->xml, UXR_REPLACE);
                break;
            }
        }

        if (uxr_run_session_until_all_status(&s_session,
                                             CR8_DDS_ENTITY_STATUS_TIMEOUT_MS,
                                             req, status, n)) {
            entities_ready = true;
        } else {
            printf("[DDS] entity creation failed (status:");
            for (size_t i = 0; i < n; ++i) printf(" %u", status[i]);
            printf(") — retry in 2s\n");
            vTaskDelay(pdMS_TO_TICKS(2000U));
            if (!cr8_dds_transport_is_bound()) return false;  // link dropped
        }
    }
    printf("[DDS] entities ready (%u rows)\n", (unsigned)n);

    // Per-DATAREADER delivery (product policy from the
    // table, contract-pinned — not an engine invariant).
    for (size_t i = 0; i < n; ++i) {
        const cr8_dds_entity_t *e = &s_cfg->entities[i];
        if (e->kind != CR8_DDS_ENTITY_DATAREADER || !e->request_data) continue;
        uxrDeliveryControl dc;
        dc.max_samples          = e->dc_max_samples;
        dc.max_elapsed_time     = e->dc_max_elapsed_time;
        dc.max_bytes_per_second = e->dc_max_bytes_per_second;
        dc.min_pace_period      = e->dc_min_pace_period;
        uxr_buffer_request_data(&s_session, s_out_rel, s_obj[i], s_in_rel, &dc);
    }
    uxr_flash_output_streams(&s_session);
    return true;
}

// ── DdsClientTask body (the SOLE caller of uxr_run_session_timeout) ───────────
void dds_client_task_fn(void *pvParameters)
{
    (void)pvParameters;

    // Fail-closed config gate: an invalid/missing config
    // refuses to run — print once, exit the task. The fw nm gate already fails
    // a build where the weak NULL default wins; this catches structurally
    // invalid STRONG configs.
    s_cfg = cr8_dds_product_config();
    const cr8_dds_cfg_err_t verr = cr8_dds_config_validate(s_cfg);
    if (verr != CR8_DDS_CFG_OK) {
        printf("[DDS] product config INVALID (%s) — DDS client refusing to run\n",
               cr8_dds_cfg_err_str(verr));
        vTaskDelete(NULL);
        return;
    }

    // This 10s tick paces the poll-fallback diagnostic log below.
    const TickType_t DIAG_LOG_PERIOD = pdMS_TO_TICKS(10000U);

    // Outer reconnect loop: re-establish session + entities when the agent
    // restarts and the transport endpoint is torn down.
    for (;;) {
        if (!dds_establish_session()) {
            printf("[DDS] link dropped during establish — resetting transport\n");
            uxr_delete_session_retries(&s_session, 0); // fire-and-forget (link already down)
            cr8_dds_transport_reset();
            vTaskDelay(pdMS_TO_TICKS(1000U));
            continue;
        }

        printf("[DDS] session entities ready; entering session loop\n");
        TickType_t last_diag = xTaskGetTickCount();

        // Inner session loop — runs until the transport endpoint is unbound.
        while (cr8_dds_transport_is_bound()) {
            // G1 PROOF: uxr_run_session_timeout is called only here. The product
            // adapter callback fires inside this call — task context, single-threaded.
            uxr_run_session_timeout(&s_session, 10 /* ms */);

            TickType_t now = xTaskGetTickCount();
            if ((TickType_t)(now - last_diag) >= DIAG_LOG_PERIOD) {
                last_diag = now;
                // Report the poll-fallback RATIO only when nonzero, so a broken
                // IRQ path is visible without log noise on a healthy link.
                uint32_t fb = g_openamp_poll_fallback_count;
                uint32_t tot = g_openamp_rx_total_count;
                if (fb > 0U) {
                    printf("[DDS] openamp RX poll-fallback %lu/%lu (IRQ path %s)\n",
                           (unsigned long)fb, (unsigned long)tot,
                           (tot != 0U && fb >= tot) ? "DEAD — all RX via poll" : "partial");
                }
            }
        }

        // Endpoint unbound (agent restart / link loss). Tear down and re-establish.
        // Fire-and-forget delete (retries=0): the transport is already unbound so
        // a retrying delete would just burn its full timeout before failing.
        printf("[DDS] transport unbound — tearing down session for reconnect\n");
        uxr_delete_session_retries(&s_session, 0);
        cr8_dds_transport_reset();
        vTaskDelay(pdMS_TO_TICKS(1000U));
    }
}
