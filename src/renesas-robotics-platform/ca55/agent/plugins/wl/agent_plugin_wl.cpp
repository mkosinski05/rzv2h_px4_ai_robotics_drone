/*
 * Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
 * SPDX-License-Identifier: Apache-2.0
 *
 * agent_plugin_wl.cpp — wheel-legged robot product plugin for CustomXRCEAgent
 *
 * Provides strong implementations of the agent_plugin_* hooks for the
 * wheel-legged robot variant. Uses YOLOv8n YOLO obstacle detection +
 * UDP broadcast. No GStreamer dependency; no hand_landmark_detector.
 *
 * NOTE (2026-05-28): WL-specific features (fp16/int8 modes, UDP detection
 * broadcast, ai_thread integration) are forward-ported from the WL repo
 * one commit at a time per plan §Phase 4 step 4.  This file is the starting
 * stub — transport-only, no AI camera by default.
 */
#include "../../core/agent_plugin.h"

#include <cstdio>
#include <cstring>
#include <cstdlib>

/*
 * WL UXRCE-DDS transport policy. The WL CR8 client (Micro-XRCE-DDS-Client) binds
 * its endpoint at a fixed address 0x0 and pre-seeds its dest_addr to 0x0 before
 * learning anything from the agent, so the agent MUST bind UXRCE at 0x0 too. The
 * client speaks raw DDS, so the legacy plaintext handshake must be OFF (it would
 * corrupt the XRCE session); instead a 1-byte dest-seeding ping is sent on bind.
 * WL also enables the Phase-B2 OpenAMP reset_epoch recovery protocol: the WL CR8
 * firmware implements the rsc_table reset_epoch tail ABI and acks on its create
 * wait-path (HW-validated), so the agent runs the barrier + peer-reset detector +
 * reconnect loop. Overrides the weak legacy (drone) policy in agent_plugin_noop.c.
 */
extern "C" const uxrce_transport_policy_t *agent_plugin_transport_policy(void)
{
    static const uxrce_transport_policy_t wl_policy = {
        0x0u,   /* uxrce_local_addr — must match CR8 client dest pre-seed */
        true,   /* uxrce_send_bind_ping */
        false,  /* uxrce_send_plaintext_handshake — raw DDS, no text frames */
        true,   /* openamp_reset_epoch_recovery — WL CR8 implements the tail ABI + ack */
    };
    return &wl_policy;
}

extern "C" void agent_plugin_pre_platform_init(void)
{
    /* WL AI camera thread forward-ported in separate PRs (plan §Phase 4 step 4).
     * No-op here until the WL ai_thread integration commit lands. */
}

extern "C" void agent_plugin_pre_transport_fini(void)
{
    /* No-op until WL AI thread is wired up. */
}

extern "C" int agent_plugin_parse_arg(int argc, char **argv, int *i)
{
    (void)argc;
    (void)argv;
    (void)i;
    return 0;
}

extern "C" const char *agent_plugin_usage_extra(void)
{
    return nullptr; /* WL args added as forward-port PRs land */
}
