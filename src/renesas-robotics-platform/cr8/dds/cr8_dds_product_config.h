/*
 * cr8_dds_product_config.h — versioned product-config hook for the platform CR8
 * DDS client (Phase B0 design rev2; v2 surface = Phase B2 design rev2).
 *
 * ONE weak/strong seam (the #4 agent-plugin pattern): the platform DDS transport
 * (B1) + session engine (B2) consume ONLY this struct; every product-specific
 * value or behavior enters through it. The platform default is a WEAK symbol
 * returning NULL (DDS disabled); a product links a STRONG cr8_dds_product_config()
 * returning its config. The firmware gate (tools/check-dds-config-binding.sh)
 * FAILS a DDS build in which the weak default wins, and the engine fail-closes
 * at init on an invalid config (cr8_dds_config_validate.c — host-testable,
 * negative matrix in tools/check-dds-config-validate.sh).
 *
 * Do NOT add product fields outside the struct; bump
 * CR8_DDS_PRODUCT_CONFIG_VERSION on ANY layout change.
 *
 * v1 -> v2 (Phase B2):
 *  - + endpoint_dest_addr (stop conflating the local endpoint
 *    address with the agent's destination in the transport pre-seed).
 *  - on_topic_data now receives the LIVE ucdrBuffer (CDR endianness preserved).
 *  - entity table: handle/object_id SPLIT + parent_handle chain + per-DATAREADER
 *    request_data/delivery control.
 */
#ifndef RZV2H_CR8_DDS_PRODUCT_CONFIG_H_
#define RZV2H_CR8_DDS_PRODUCT_CONFIG_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CR8_DDS_PRODUCT_CONFIG_VERSION 2u

/* Upper bound on the entity table (validation fail-closes above this). */
#define CR8_DDS_MAX_ENTITIES 16u

struct rpmsg_device;   /* OpenAMP fwd decls — providers return the product's vdev objects */
struct rpmsg_virtio_device;
struct ucdrBuffer;     /* eProsima microcdr fwd decl — adapter sources include microcdr */

/* Entity kinds (engine maps these to the XRCE UXR_*_ID object-id kinds). */
typedef enum cr8_dds_entity_kind {
    CR8_DDS_ENTITY_PARTICIPANT = 1,
    CR8_DDS_ENTITY_TOPIC       = 2,
    CR8_DDS_ENTITY_SUBSCRIBER  = 3,
    CR8_DDS_ENTITY_DATAREADER  = 4,
    CR8_DDS_ENTITY_PUBLISHER   = 5,
    CR8_DDS_ENTITY_DATAWRITER  = 6,
} cr8_dds_entity_kind_t;

/* One entity-creation row (`handle` = ROW identity for the
 * parent chain, SEPARATE from `object_id` = the raw XRCE object id passed to
 * uxr_object_id(object_id, kind) — products keep their historical raw IDs).
 * Rows are created in ARRAY ORDER; parent_handle must reference an EARLIER row
 * (0 = no parent; required for PARTICIPANT, forbidden otherwise). */
typedef struct cr8_dds_entity {
    uint16_t    handle;        /* row identity, unique, nonzero               */
    uint16_t    parent_handle; /* earlier row's handle; 0 only for PARTICIPANT */
    uint16_t    object_id;     /* raw XRCE object id (kind-scoped)            */
    uint8_t     kind;          /* cr8_dds_entity_kind_t                       */
    const char *xml;           /* entity creation XML ("" = agent defaults)   */

    /* DATAREADER rows only (delivery control is per-reader
     * product policy, contract-pinned — NOT an engine invariant). The dc_*
     * fields mirror uxrDeliveryControl (all uint16): max_samples 0xFFFF =
     * UXR_MAX_SAMPLES_UNLIMITED; elapsed/bytes 0 = unlimited. */
    uint8_t     request_data;            /* 1 = engine requests delivery after create */
    uint16_t    dc_max_samples;
    uint16_t    dc_max_elapsed_time;
    uint16_t    dc_max_bytes_per_second;
    uint16_t    dc_min_pace_period;
} cr8_dds_entity_t;

typedef struct cr8_dds_product_config {
    uint32_t version;        /* MUST equal CR8_DDS_PRODUCT_CONFIG_VERSION */

    /* ── OpenAMP provider boundary: the vdev OWNER stays product-side */
    struct rpmsg_device *(*get_rpmsg_device)(void);
    void                *(*get_platform)(void);

    /* ── transport policy (mirrors shared/contracts wl_xrce_contract.json) */
    const char *endpoint_name;     /* e.g. "rpmsg-service-1" */
    uint32_t    endpoint_local_addr;
    uint32_t    endpoint_dest_addr;/* agent's UXRCE endpoint addr (dest pre-seed);
                                      v2 — no longer conflated with local_addr  */
    uint8_t     send_bind_ping;
    uint8_t     send_plaintext_handshake;

    /* ── session identity + reliable-stream sizing (consumed by the B2 engine) */
    uint32_t    session_key;       /* product XRCE client key (contract-pinned) */
    uint16_t    domain_id;
    uint8_t    *out_reliable_buf;  /* product-owned static buffers */
    size_t      out_reliable_len;
    uint8_t    *in_reliable_buf;
    size_t      in_reliable_len;
    uint16_t    reliable_history;

    /* ── entity table (XML stays product policy — contract-pinned) */
    const cr8_dds_entity_t *entities;
    size_t                  entity_count;

    /* ── data-plane adapter (deserialization/sink NEVER enters core).
     * Called from the engine's topic callback in DDS-task context, single-
     * threaded. `entity_handle` = the delivering DATAREADER's table-row HANDLE
     * (the engine demuxes the raw XRCE object id back to the row).
     * UNMATCHED deliveries are DROPPED by the engine (counted +
     * rate-limited log; B3 policy) — the adapter NEVER sees handle 0.
     * `ub` is the LIVE CDR buffer (endianness preserved) and is ONLY valid for
     * the duration of the call — the adapter MUST NOT store it. */
    void (*on_topic_data)(uint16_t entity_handle, struct ucdrBuffer *ub, uint16_t len);

    /* ── product reset/teardown seams */
    void (*ingress_reset)(void);            /* product ingress reset (e.g. a jump-
                                               seq high-water reset) on reconnect  */
    void (*session_first_sample_reset)(void);
    /* teardown ORDER is owned by the vdev owner calling the platform's explicit
     * export cr8_dds_transport_on_vdev_teardown() — NOT a callback here. */

    /* ── metrics + task shape */
    void (*metrics_on_sample)(uint32_t bytes);
    uint16_t task_stack_words;
    uint8_t  task_priority;
} cr8_dds_product_config_t;

/* WEAK platform default returns NULL (DDS disabled). A product links a STRONG
 * definition. The fw gate proves the binding. */
const cr8_dds_product_config_t *cr8_dds_product_config(void);

#ifdef __cplusplus
}
#endif
#endif /* RZV2H_CR8_DDS_PRODUCT_CONFIG_H_ */
