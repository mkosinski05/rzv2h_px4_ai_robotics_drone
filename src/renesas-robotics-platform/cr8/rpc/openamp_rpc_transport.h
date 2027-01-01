/*
 * Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

/*
 * RPC transport hook seam (RPC move PR-B).
 *
 * The generic RPC client TU (openamp_rpc_client.c) reaches the product's
 * OpenAMP integration ONLY through these hooks; it must not reference the
 * product globals directly (rpmsg_ept, px4_openamp_transport_lock/unlock,
 * is_rpmsg_ept_ready).  The product provides the one strong binding TU
 * (drone: src/runtime/openamp_rpc_transport_binding.c).
 *
 * The hooks are REQUIRED symbols (no weak defaults): a product that compiles
 * the RPC client without a transport binding must fail at link, not fall
 * through to a silent no-op on the flight boot path.
 */

#ifndef OPENAMP_RPC_TRANSPORT_H
#define OPENAMP_RPC_TRANSPORT_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

struct rpmsg_endpoint;

/* The product's RPC rpmsg endpoint (RPMsg channel 0). Returns a stable
 * pointer to the endpoint object; never NULL (readiness is a separate
 * question — see cr8_rpc_transport_ready()). */
struct rpmsg_endpoint *cr8_rpc_transport_ept(void);

/* Serialize access to the shared virtio transport (RPC vs UXRCE-DDS vs
 * logger stream contend for the same virtio device). */
void cr8_rpc_transport_lock(void);
void cr8_rpc_transport_unlock(void);

/* Full endpoint-ready check: rdev bound, destination address resolved,
 * OpenAMP endpoint ready. */
bool cr8_rpc_transport_ready(void);

/* Pump rpmsg/remoteproc notifications when IRQ kicks may be missing.
 * Product topology knowledge: walks the endpoint's rpmsg device down to the
 * owning remoteproc and polls it (the walk assumes the rpmsg-virtio-over-
 * remoteproc stack and is NOT generic). Called from the client's poll-driven
 * response wait loop. */
void cr8_rpc_transport_poll(void);

#ifdef __cplusplus
}
#endif

#endif /* OPENAMP_RPC_TRANSPORT_H */
