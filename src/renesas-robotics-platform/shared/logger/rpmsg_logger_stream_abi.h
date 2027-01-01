/*
 * Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * rpmsg_logger_stream_abi.h — the CANONICAL CR8<->CA55 logger fast-path ABI for the
 * RZ/V2H family (ADR-0006 .ulog stream: rpmsg-logger service on vdev1 + the SDRAM ring
 * at RZV_SDRAM_LOGGER_SHM_ADDR).
 *
 * Single source of truth shared by BOTH cores:
 *   - CR8 / FreeRTOS writer (C)   — drone src/rpc/remote_storage_rpc.c
 *   - CA55 / Linux drain  (C++)   — ca55/agent/core/custom_agent.cpp
 *     (compiled only when CUSTOM_AGENT_HAS_RPMSG_LOGGER, i.e. CONFIG_RPMSG_LOGGER)
 *
 * Both cores read/write log_stream_hdr over RPMsg and logger_shm_ctrl in shared SDRAM
 * at FIXED offsets, so this header must compile IDENTICALLY (byte-ABI) under C and C++.
 * Validated by tools/check-logger-stream-abi.py. Layout-phase L1 of
 * docs/rpmsg-logger-option-b-design.md de-duplicated the previous two hand-maintained
 * copies into this file — do NOT redefine these types/constants elsewhere.
 *
 * Wire format and SHM are little-endian (CR8 + CA55 are both LE).
 */

#ifndef RZV2H_RPMSG_LOGGER_STREAM_ABI_H_
#define RZV2H_RPMSG_LOGGER_STREAM_ABI_H_

#include <stdint.h>

/* Ring geometry (addresses + sizes) comes from the canonical SDRAM layout. */
#include "../../cr8/openamp/rzv_sdram_layout.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Message types for the logger stream protocol (log_stream_hdr.msg_type).
 * Protocol v1 ("rpmsg-logger-1", option-B L2+): the ACK/FSYNC types below are the
 * capability the versioned service name advertises — a CR8 announcing
 * "rpmsg-logger-1" implements the acked flush/fsync handshakes and the D4 reset
 * semantics; pre-v1 firmware announced "rpmsg-logger-0" and is never bound by a
 * v1 agent (fail-closed cross-version handshake). */
#define LOG_STREAM_MSG_WRITE      0x01u  /* CR8->CA55: write raw data to CA55 fd          */
#define LOG_STREAM_MSG_FLUSH      0x02u  /* CR8->CA55: drain+fdatasync+release fd, then ACK */
#define LOG_STREAM_MSG_KICK       0x03u  /* CR8->CA55: wake the drain thread (>=16KB)     */
#define LOG_STREAM_MSG_FLUSH_ACK  0x04u  /* CA55->CR8: FLUSH completed for ca55_fd        */
#define LOG_STREAM_MSG_FSYNC      0x05u  /* CR8->CA55: drain+fdatasync fd (fd stays open) */
#define LOG_STREAM_MSG_FSYNC_ACK  0x06u  /* CA55->CR8: FSYNC completed for ca55_fd        */

/* Max data bytes per logger stream message:
 * RPMsg 512B - rpmsg_hdr(16) - log_stream_hdr(8) = 488B. */
#define LOG_STREAM_MAX_CHUNK  488u

/* Magic marking an initialized logger_shm_ctrl ("LOGS"). */
#define LOG_SHM_MAGIC 0x4C4F4753U

/* Logger stream message header (8 bytes, same layout on CR8 and CA55). */
struct log_stream_hdr {
    uint8_t  msg_type;   /* LOG_STREAM_MSG_*                              */
    uint8_t  reserved;
    uint16_t data_len;   /* bytes of payload following this header        */
    int32_t  ca55_fd;    /* CA55 file descriptor returned by RPC FS_OPEN  */
};

/* Per-stream control block + ring buffer in shared SDRAM.
 * CR8 is the producer (head, active_fd, magic, dropped_bytes); the CA55 agent is the
 * consumer (tail). The whole ctrl block is 32 bytes ahead of the data ring. */
struct logger_shm_ctrl {
    uint32_t magic;
    uint32_t buffer_size;
    volatile uint32_t head;
    volatile uint32_t tail;
    uint32_t dropped_bytes;
    int32_t  active_fd;
    uint32_t reserved[2];
    uint8_t  data[RZV_SDRAM_LOGGER_BUF_SIZE];
};

struct logger_shm_region {
    struct logger_shm_ctrl streams[RZV_SDRAM_LOGGER_STREAM_COUNT];
};

#ifdef __cplusplus
}  /* extern "C" */
#define RZV2H_LOGSTREAM_STATIC_ASSERT(cond, msg) static_assert(cond, msg)
#else
#define RZV2H_LOGSTREAM_STATIC_ASSERT(cond, msg) _Static_assert(cond, msg)
#endif

RZV2H_LOGSTREAM_STATIC_ASSERT(sizeof(struct log_stream_hdr) == 8,
                              "log_stream_hdr must be 8 bytes on the wire");
RZV2H_LOGSTREAM_STATIC_ASSERT(sizeof(struct logger_shm_ctrl) == RZV_SDRAM_LOGGER_STREAM_BYTES,
                              "logger_shm_ctrl size must match shared SDRAM stream size");
RZV2H_LOGSTREAM_STATIC_ASSERT(sizeof(struct logger_shm_region) == RZV_SDRAM_LOGGER_SHM_BYTES,
                              "logger_shm_region size must match shared SDRAM reservation");

#endif /* RZV2H_RPMSG_LOGGER_STREAM_ABI_H_ */
