/*
 * Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
 * SPDX-License-Identifier: BSD-3-Clause
 */
/**
 * @file rpc_logger_stream.h
 * @brief Logger fast-path hook surface consumed by the generic FS client
 *        (cr8/rpc/rpc_fs_client.c): latch-per-fd stream writes, acked
 *        flush/fsync, lifecycle. Split out of remote_storage_rpc.c in RPC
 *        consolidation PR-A; header moved to the platform in PR-C.
 *
 *        These are REQUIRED symbols (no weak defaults): the product that
 *        compiles rpc_fs_client.c provides the implementing TU (drone:
 *        src/rpc/rpc_logger_stream.c — PX4 .ulg policy + SHM ring). A product
 *        without a logger stream must still provide the surface (stubs with
 *        logger_stream_ready() == false short-circuit every fast-path call
 *        site back to plain RPC).
 */
#ifndef RZV_RPC_LOGGER_STREAM_H_
#define RZV_RPC_LOGGER_STREAM_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>

#ifdef __cplusplus
extern "C" {
#endif

/* fd classification + latch table (D2.1: transport latched at registration) */
bool is_logger_fd(int fd);
bool logger_open_intends_write(int flags);
bool logger_stream_ready(void);
void logger_fd_register(int fd);
void logger_fd_unregister(int fd);
bool logger_fd_latched_stream(int fd);

/* stream data path + acked control */
ssize_t rzv_logger_stream_write(int ca55_fd, const void *buffer, size_t buflen);
int     rzv_logger_stream_flush_acked(int ca55_fd);
int     logger_stream_request_ack(uint8_t req_type, uint8_t ack_type, int ca55_fd);
void    rzv_logger_stream_release(int ca55_fd);

/* lifecycle (called from main_task_entry / transport cleanup / RX dispatcher) */
void rzv_logger_stream_reset(void);
void rzv_logger_stream_ack_deliver(uint8_t msg_type, int32_t ca55_fd);

#ifdef __cplusplus
}
#endif
#endif /* RZV_RPC_LOGGER_STREAM_H_ */
