/*
 * Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
 * SPDX-License-Identifier: Apache-2.0
 *
 * agent_plugin_noop.c — weak no-op implementations of the plugin hook API.
 *
 * These are compiled into CustomXRCEAgent_core. When a product plugin
 * (agent_plugin_drone, agent_plugin_wl) is also linked, its strong
 * definitions override these weak ones at link time.
 *
 * If you build the agent without any product plugin these no-ops run and the
 * agent operates transport-only (no AI camera, no product-specific args).
 */
#include "agent_plugin.h"

/*
 * LEGACY (drone) transport policy. This is NOT a neutral default: it preserves
 * the historical drone behavior — OpenAMP auto-assigned UXRCE address and the
 * plaintext "UXRCE_HANDSHAKE_FROM_CA55" handshake, no bind ping. A product that
 * needs raw-DDS behavior (e.g. wheel-legged) MUST override
 * agent_plugin_transport_policy() with its own policy.
 */
__attribute__((weak))
const uxrce_transport_policy_t *agent_plugin_transport_policy(void)
{
    static const uxrce_transport_policy_t legacy = {
        UXRCE_LOCAL_ADDR_AUTO, /* uxrce_local_addr */
        false,                 /* uxrce_send_bind_ping */
        true,                  /* uxrce_send_plaintext_handshake */
        false,                 /* openamp_reset_epoch_recovery — OFF for legacy/drone:
                                * its CR8 lacks the reset_epoch tail ABI + ack, so the
                                * barrier would fail-closed on every (re)connect. */
    };
    return &legacy;
}

__attribute__((weak))
void agent_plugin_pre_platform_init(void) {}

__attribute__((weak))
void agent_plugin_pre_transport_fini(void) {}

__attribute__((weak))
int agent_plugin_parse_arg(int argc, char **argv, int *i)
{
    (void)argc;
    (void)argv;
    (void)i;
    return 0;
}

__attribute__((weak))
const char *agent_plugin_usage_extra(void)
{
    return 0; /* NULL — C guarantees integer 0 converts to null pointer */
}

/* RPC server hooks. The no-RPC product (e.g. WL) keeps these weak no-ops: no
 * server is started, and any RPC-magic frame the core demuxes is silently
 * dropped (enqueue returns true = handled, so core does NOT log an error). */
__attribute__((weak))
bool agent_plugin_rpc_init(void)
{
    return true; /* no RPC server — OK to proceed */
}

__attribute__((weak))
bool agent_plugin_rpc_enqueue(struct rpmsg_endpoint *ept, const void *data, size_t len)
{
    (void)ept;
    (void)data;
    (void)len;
    return true; /* consumed/handled (drop) — a no-RPC product must not error on a stray frame */
}

__attribute__((weak))
void agent_plugin_rpc_shutdown(void) {}
