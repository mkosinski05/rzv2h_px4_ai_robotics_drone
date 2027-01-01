/*
 * Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
 * SPDX-License-Identifier: Apache-2.0
 *
 * agent_plugin_drone.cpp — drone product plugin for CustomXRCEAgent
 *
 * Provides strong implementations of the agent_plugin_* hooks for the drone
 * variant. Compiled into agent_plugin_drone (static lib); never linked into
 * agent_plugin_wl or cr8_log_reader.
 *
 * AI camera thread is opt-in: it starts only when --qgc-ip (or the QGC_IP
 * env var) is set. If no IP is configured the agent runs transport-only,
 * identical to a core-only build.
 *
 * TRANSPORT POLICY: drone intentionally does NOT override
 * agent_plugin_transport_policy(); it inherits the weak LEGACY policy from
 * agent_plugin_noop.c (auto UXRCE address + plaintext handshake, no bind ping).
 * Do not change drone transport behavior here without a drone HIL smoke test —
 * the PX4 uxrce_dds_client side depends on the legacy bind/handshake.
 */
#include "../../core/agent_plugin.h"
#include "../../core/px4_openamp_rpc_server.h"   /* PX4 RPC server now lives in this (drone) plugin */
#include "../../ai/ai_thread.h"
#include "../../ai/obstacle_processor.h"

#include <pthread.h>
#include <cstdio>
#include <cstring>
#include <cstdlib>

/* ai_thread.cpp declares this as C++ linkage (no extern "C") — match it here.
 * Stores the latest obstacle packet for forwarding to CR8 via DDS (Phase 6). */
static AI::ObstacleAvoidPacket s_last_obstacle_pkt{};
void ai_update_obstacle_packet(const AI::ObstacleAvoidPacket& pkt)
{
    s_last_obstacle_pkt = pkt;
}

/* Extern volatile flag that ai_thread.cpp reads to know when to stop. */
volatile bool ai_thread_running = false;

static pthread_t          s_ai_thread;
static AI::AiThreadConfig s_ai_cfg = AI::AiThreadDefaultConfig();

/* 256 B accommodates ~16 comma-separated "aaa.bbb.ccc.ddd" IPs. */
static char s_qgc_ip[256] = {};

extern "C" void agent_plugin_pre_platform_init(void)
{
    if (!s_ai_cfg.qgc_dest_ip || s_ai_cfg.qgc_dest_ip[0] == '\0') return;

    ai_thread_running = true;
    if (pthread_create(&s_ai_thread, nullptr, AI::ai_camera_thread_func, &s_ai_cfg) != 0) {
        fprintf(stderr, "[drone-plugin] Failed to create AI camera thread\n");
        ai_thread_running = false;
    } else {
        fprintf(stderr, "[drone-plugin] AI camera thread started — QGC stream → %s:5600 (%d kbps)\n",
                s_ai_cfg.qgc_dest_ip, s_ai_cfg.qgc_bitrate / 1000);
    }
}

extern "C" void agent_plugin_pre_transport_fini(void)
{
    if (!ai_thread_running) return;
    ai_thread_running = false;
    pthread_join(s_ai_thread, nullptr);
}

extern "C" int agent_plugin_parse_arg(int argc, char **argv, int *i)
{
    if (strcmp(argv[*i], "--qgc-ip") == 0 && *i + 1 < argc) {
        ++(*i);
        strncpy(s_qgc_ip, argv[*i], sizeof(s_qgc_ip) - 1);
        s_ai_cfg.qgc_dest_ip = s_qgc_ip;
        fprintf(stderr, "QGC H.264 stream target: %s:5600\n", s_qgc_ip);
        return 1;
    }
    if (strcmp(argv[*i], "--qgc-bitrate") == 0 && *i + 1 < argc) {
        ++(*i);
        s_ai_cfg.qgc_bitrate = atoi(argv[*i]);
        fprintf(stderr, "QGC H.264 bitrate: %d kbps\n", s_ai_cfg.qgc_bitrate / 1000);
        return 1;
    }
    if (strcmp(argv[*i], "--ai-model") == 0 && *i + 1 < argc) {
        ++(*i);
        s_ai_cfg.model_dir = argv[*i];
        return 1;
    }
    if (strcmp(argv[*i], "--ai-camera") == 0 && *i + 1 < argc) {
        ++(*i);
        s_ai_cfg.camera_device = argv[*i];
        return 1;
    }
    return 0;
}

extern "C" const char *agent_plugin_usage_extra(void)
{
    return " [--qgc-ip <IP>] [--qgc-bitrate <bps>] [--ai-model <dir>] [--ai-camera <dev>]";
}

/* ── PX4 RPC server hooks (drone owns the file/socket/clock/reboot RPC) ──────── */
extern "C" bool agent_plugin_rpc_init(void)
{
    return px4_openamp_rpc_server_init_async();
}

extern "C" bool agent_plugin_rpc_enqueue(struct rpmsg_endpoint *ept, const void *data, size_t len)
{
    return px4_openamp_rpc_server_enqueue(ept, data, len);
}

extern "C" void agent_plugin_rpc_shutdown(void)
{
    px4_openamp_rpc_server_shutdown_async();
}
