/*
 * Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * openamp_rpc_wire.h — the CANONICAL CR8<->CA55 RPC wire ABI for the RZ/V2H family.
 *
 * This is the single source of truth shared by BOTH cores:
 *   - CR8 / FreeRTOS RPC client (C)    — e.g. drone src/rpc/openamp_rpc.h (a shim including this)
 *   - CA55 / Linux  RPC server  (C++)  — ca55/agent/core/rpc/openamp_rpc.h (a shim including this)
 *
 * The two cores read/write px4_rpc_header at FIXED offsets over RPMsg, so this header must compile
 * IDENTICALLY (byte-ABI) under C and C++. Validated by tools/check-rpc-wire-abi.py.
 *
 * Wire format is little-endian (RZ/V2H CR8 + CA55 are both LE). A historical WL variant used
 * uint32_t category/opcode + magic 0x87654321 and was incompatible — do NOT reintroduce; the ABI
 * gate guards against drift.
 *
 * NOTE: plain enums (no fixed-underlying-type base) for strict C compatibility. The enum *values*
 * are the contract; px4_rpc_header stores category/opcode as uint16_t, so the enum underlying type
 * does not affect the wire ABI.
 */

#ifndef RZV2H_OPENAMP_RPC_WIRE_H_
#define RZV2H_OPENAMP_RPC_WIRE_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum px4_rpc_category {
	PX4_RPC_CATEGORY_SOCKET = 1,
	PX4_RPC_CATEGORY_FS     = 2,
};

enum px4_rpc_socket_op {
	PX4_RPC_SOCKET            = 1,
	PX4_RPC_BIND              = 2,
	PX4_RPC_CONNECT           = 3,
	PX4_RPC_LISTEN            = 4,
	PX4_RPC_ACCEPT            = 5,
	PX4_RPC_SETSOCKOPT        = 6,
	PX4_RPC_SHUTDOWN          = 7,
	PX4_RPC_SEND              = 8,
	PX4_RPC_RECV              = 9,
	PX4_RPC_GETSOCKNAME       = 10,
	PX4_RPC_GETPEERNAME       = 11,
	PX4_RPC_CLOSE_SOCKET      = 12,
	PX4_RPC_SOCKET_IOCTL      = 13,
};

enum px4_rpc_fs_op {
	PX4_RPC_FS_OPEN   = 1,
	PX4_RPC_FS_READ   = 2,
	PX4_RPC_FS_WRITE  = 3,
	PX4_RPC_FS_CLOSE  = 4,
	PX4_RPC_FS_LSEEK  = 5,
	PX4_RPC_FS_FSYNC  = 6,
	PX4_RPC_FS_UNLINK = 7,
	PX4_RPC_FS_ACCESS = 8,
	PX4_RPC_FS_IOCTL  = 9,
	PX4_RPC_FS_MKDIR  = 10,
	PX4_RPC_FS_RMDIR  = 11,
	PX4_RPC_FS_TRUNCATE = 12,
	/* Sent by CR8 on reconnect (JLink reset / warm boot without CA55 restart).
	 * CA55 closes all stale file descriptors and clears buffered state. */
	PX4_RPC_FS_SESSION_RESET = 13,

	/* Directory listing — used by mavlink_log_handler and mavlink_ftp */
	PX4_RPC_FS_OPENDIR  = 14,   /* path → dir_handle (int) */
	PX4_RPC_FS_READDIR  = 15,   /* dir_handle → d_name[256] + d_type[1] */
	PX4_RPC_FS_CLOSEDIR = 16,   /* dir_handle → void */

	/* Atomic file rename — used by mavlink_log_handler ($log$.txt → logdata.txt) */
	PX4_RPC_FS_RENAME   = 17,   /* old_path + new_path → 0 or -errno */

	/* File stat — returns mode, size, mtime for date display in QGC log list */
	PX4_RPC_FS_STAT     = 18,   /* path → { int32 mode, int64 size, int64 mtime } */

	/* Clock sync — CR8 forwards QGC SYSTEM_TIME to CA55 so file mtimes are correct */
	PX4_RPC_CA55_CLOCK_SETTIME = 19,  /* int64 unix_sec → 0 or -errno */

	/* System management — CA55 reboots the whole Linux side, which also resets CR8 */
	PX4_RPC_CA55_SYSTEM_REBOOT = 20,  /* no payload → 0 or -errno */

	/* Log session management — CA55 owns session dir creation and logdata.txt rebuild.
	 * SESSION_OPEN: CR8 sends ARM timestamp; CA55 scans log dirs, creates sessXXX/,
	 *               opens the .ulg file, returns fd (used for stream channel routing).
	 * SESSION_CLOSE: CR8 sends fd; CA55 flushes+closes file, rebuilds logdata.txt. */
	PX4_RPC_FS_SESSION_OPEN  = 21,  /* uint64 timestamp_us → fd (≥0) or -errno */
	PX4_RPC_FS_SESSION_CLOSE = 22,  /* int32 fd → 0 or -errno */
};

#define PX4_RPC_MAGIC 0x52504330u /* "RPC0" */

#pragma pack(push, 1)
struct px4_rpc_header {
	uint32_t magic;        /* offset  0: PX4_RPC_MAGIC */
	uint16_t category;     /* offset  4: enum px4_rpc_category */
	uint16_t opcode;       /* offset  6: operation within the category */
	int32_t  request_id;   /* offset  8 */
	int32_t  return_value; /* offset 12 */
	int32_t  errno_value;  /* offset 16 */
	uint32_t payload_size; /* offset 20: bytes following this header */
};
#pragma pack(pop)

/* ABI invariants — must hold identically on CR8 (C) and CA55 (C++). */
#ifdef __cplusplus
#include <cstddef>
#define RZV2H_RPC_STATIC_ASSERT(cond, msg) static_assert(cond, msg)
#else
#include <stddef.h>
#define RZV2H_RPC_STATIC_ASSERT(cond, msg) _Static_assert(cond, msg)
#endif

RZV2H_RPC_STATIC_ASSERT(sizeof(struct px4_rpc_header) == 24, "RPC ABI: px4_rpc_header must be 24 bytes");
RZV2H_RPC_STATIC_ASSERT(offsetof(struct px4_rpc_header, magic)        ==  0, "RPC ABI offset: magic");
RZV2H_RPC_STATIC_ASSERT(offsetof(struct px4_rpc_header, category)     ==  4, "RPC ABI offset: category");
RZV2H_RPC_STATIC_ASSERT(offsetof(struct px4_rpc_header, opcode)       ==  6, "RPC ABI offset: opcode");
RZV2H_RPC_STATIC_ASSERT(offsetof(struct px4_rpc_header, request_id)   ==  8, "RPC ABI offset: request_id");
RZV2H_RPC_STATIC_ASSERT(offsetof(struct px4_rpc_header, return_value) == 12, "RPC ABI offset: return_value");
RZV2H_RPC_STATIC_ASSERT(offsetof(struct px4_rpc_header, errno_value)  == 16, "RPC ABI offset: errno_value");
RZV2H_RPC_STATIC_ASSERT(offsetof(struct px4_rpc_header, payload_size) == 20, "RPC ABI offset: payload_size");

#ifdef __cplusplus
}
#endif

#endif /* RZV2H_OPENAMP_RPC_WIRE_H_ */
