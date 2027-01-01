#pragma once

// CR8 OpenAMP transport adapter for Micro-XRCE-DDS-Client — platform-owned
// (Phase B1, docs/cr8-dds-client-move-plan.md design rev2).
//
// Product-specific values/behavior enter ONLY through the versioned config seam
// cr8_dds_product_config() (cr8_dds_product_config.h): OpenAMP device/platform
// providers, endpoint name/local addr, ingress/first-sample reset hooks. The
// endpoint is created on the SHARED vdev 0 owned by the product (the CA55 agent
// is the vdev MASTER and expects both the RPC and UXRCE services on it).
//
// Threading contract (G1 evidence, retained from the WL original):
//   cr8_dds_transport_read() blocks on a FreeRTOS binary semaphore that is
//   signalled by cr8_uxrce_msg_received() (called from the OpenAMP endpoint
//   callback in ISR or task context). The XRCE session loop (the product's DDS
//   client task) calls uxr_run_session_timeout() → transport_read() in the SAME
//   task context, so all subscriber callbacks are (a) task-context and
//   (b) single-threaded.

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

// Called from the OpenAMP endpoint callback (ISR or task context).
// Copies data into the ring buffer and signals the RX semaphore.
bool cr8_uxrce_msg_received(const void *data, size_t len);

// uxrCustomTransport function pointers — registered by the product session code.
struct uxrCustomTransport; // forward-declared; full type from client headers
bool   cr8_dds_transport_open  (struct uxrCustomTransport *t);
bool   cr8_dds_transport_close (struct uxrCustomTransport *t);
size_t cr8_dds_transport_write (struct uxrCustomTransport *t,
                                 const uint8_t *buf, size_t len, uint8_t *err);
size_t cr8_dds_transport_read  (struct uxrCustomTransport *t,
                                 uint8_t *buf, size_t len,
                                 int timeout_ms, uint8_t *err);

// Initialise the transport: acquire the product config (refuses on the weak
// NULL default or a version mismatch), fetch the shared vdev from the product
// provider, create the UXRCE endpoint, reset the RX ring.
// Must be called from task context before the DDS session starts.
// Returns true when the endpoint is ready.
bool cr8_dds_transport_init(void);

// Mark endpoint as unbound (call from unbind callback).
void cr8_dds_transport_unbind(void);

// True while the UXRCE endpoint is bound and usable (not unbound/reset).
bool cr8_dds_transport_is_bound(void);

// Drop references to the (possibly torn-down) vdev/endpoint so a subsequent
// cr8_dds_transport_init() re-acquires the fresh vdev and recreates the endpoint.
// Used by the product DDS task's reconnect path after CA55 restarts.
void cr8_dds_transport_reset(void);

// Reconnect teardown ordering (the product vdev owner MUST follow this; the
// sequence is gated product-side):
//   1. publish NULL from the config's get_rpmsg_device() provider source
//      (e.g. SetOpenAmpDevice(NULL)) — so a racing init re-fetches NULL
//   2. cr8_dds_transport_on_vdev_teardown()— destroy the UXRCE endpoint while the
//                                            vdev is STILL valid (removed from the
//                                            OpenAMP list) and mark the transport down
//   3. release the vdev (platform_release_rpmsg_vdev())
void cr8_dds_transport_on_vdev_teardown(void);

#ifdef __cplusplus
}
#endif
