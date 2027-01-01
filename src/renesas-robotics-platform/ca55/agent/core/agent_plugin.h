/*
 * Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
 * SPDX-License-Identifier: Apache-2.0
 *
 * agent_plugin.h — product plugin hook API for CustomXRCEAgent
 *
 * CustomXRCEAgent_core calls these four hooks at well-defined points.
 * Product plugins (agent_plugin_drone, agent_plugin_wl) provide strong
 * implementations. When no plugin is linked, the weak no-ops in
 * agent_plugin_noop.c are used.
 *
 * RULE: this header must NEVER reference any product macro.
 * Product selection is done by which plugin target is linked,
 * not by compile-time conditionals here.
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>   /* size_t (RPC enqueue hook) */

#ifdef __cplusplus
extern "C" {
#endif

/* Forward declaration only — a pointer, so this header stays OpenAMP-agnostic
 * (and product-macro-free). The RPC hooks below carry it opaquely. */
struct rpmsg_endpoint;

/*
 * Generic UXRCE-DDS transport policy. This is a CORE type — it must never
 * reference any product-specific compile macro. Products select behavior by
 * which plugin is linked, via agent_plugin_transport_policy().
 *
 *  - uxrce_local_addr: the local RPMsg address the agent binds for the UXRCE-DDS
 *    endpoint. UXRCE_LOCAL_ADDR_AUTO means "let OpenAMP auto-assign" (== the
 *    OpenAMP RPMSG_ADDR_ANY value). A fixed value (e.g. 0x0) is used when the CR8
 *    client pre-seeds its dest_addr and therefore requires a deterministic agent
 *    address; the core bind asserts the assigned address matches and fails hard
 *    otherwise.
 *  - uxrce_send_bind_ping: send a 1-byte dest-seeding ping after binding so a CR8
 *    client that does not learn the agent address via name-service can still
 *    target it. Used by transports that do NOT use the plaintext handshake.
 *  - uxrce_send_plaintext_handshake: send the legacy "UXRCE_HANDSHAKE_FROM_CA55"
 *    text on bind (drone-legacy behavior). MUST be false for raw-DDS clients,
 *    where a non-DDS text frame would corrupt the XRCE session.
 *  - openamp_reset_epoch_recovery: enable the full Phase-B2 OpenAMP reset-epoch
 *    recovery protocol (cross-core reset_epoch barrier on vdev (re)create + full
 *    CTL/SHM vring zero + no status-clear on release/create-err + peer-reset
 *    detector + the reconnect retry loop). Requires a CR8 peer that implements
 *    the rsc_table reset_epoch tail ABI and acks on its create wait-path. When
 *    false (LEGACY/drone), the agent keeps the create-once + status-clear-on-
 *    release behavior; enabling it against a CR8 that never acks would fail-closed
 *    on every (re)connect. See shared/contracts/wl_xrce_contract.json
 *    (root_fixes_required.B2_reset_epoch_handshake, capability_gated).
 */
#define UXRCE_LOCAL_ADDR_AUTO (0xFFFFFFFFu)  /* == OpenAMP RPMSG_ADDR_ANY */

typedef struct {
    uint32_t uxrce_local_addr;
    bool     uxrce_send_bind_ping;
    bool     uxrce_send_plaintext_handshake;
    bool     openamp_reset_epoch_recovery;
} uxrce_transport_policy_t;

/*
 * Returns the product's UXRCE-DDS transport policy. The weak no-op
 * (agent_plugin_noop.c) returns the LEGACY (drone) policy — auto address,
 * plaintext handshake on, no bind ping — so products that do not override keep
 * their existing behavior. The returned pointer must have static lifetime.
 */
const uxrce_transport_policy_t *agent_plugin_transport_policy(void);

/*
 * Called from init_function(), before platform_init().
 * Starts product-specific threads (e.g. AI camera) that do not depend on
 * libmetal / OpenAMP / RPMsg endpoints.
 */
void agent_plugin_pre_platform_init(void);

/*
 * Called from fini_function(), before joining the transport threads.
 * Stops product-specific threads started in agent_plugin_pre_platform_init().
 */
void agent_plugin_pre_transport_fini(void);

/*
 * Try to consume one command-line argument at argv[*i].
 * May consume one additional argument by advancing *i by 1 (for "--flag value").
 * Returns 1 if the argument was consumed, 0 if not recognized.
 */
int agent_plugin_parse_arg(int argc, char **argv, int *i);

/*
 * Returns a static string with extra usage options for product-specific flags,
 * or NULL when the plugin adds no options.
 */
const char *agent_plugin_usage_extra(void);

/*
 * Product RPC server lifecycle + RX, behind the plugin boundary so CORE carries no
 * PX4-specific RPC code. Core owns the SHARED channel-0 transport + the is_rpc_message()
 * demux + the rpc/openamp_rpc.h wire ABI; the PRODUCT owns the handler (drone: the PX4
 * file/socket/clock/reboot RPC server + param converter; WL: none).
 *
 *  - agent_plugin_rpc_init: start the product RPC server (e.g. async worker pool).
 *    Weak no-op returns true ("no server, proceed").
 *  - agent_plugin_rpc_enqueue: hand ONE RPC-magic frame (already demuxed by the core via
 *    is_rpc_message()) to the product server. TRI-STATE: true = consumed/handled;
 *    false = RPC plugin present but enqueue failed (only then does core log an error).
 *    Weak no-op returns true (silently drops a stray RPC frame on a no-RPC product).
 *  - agent_plugin_rpc_shutdown: stop the product RPC server. Weak no-op.
 */
bool agent_plugin_rpc_init(void);
bool agent_plugin_rpc_enqueue(struct rpmsg_endpoint *ept, const void *data, size_t len);
void agent_plugin_rpc_shutdown(void);

#ifdef __cplusplus
}
#endif
