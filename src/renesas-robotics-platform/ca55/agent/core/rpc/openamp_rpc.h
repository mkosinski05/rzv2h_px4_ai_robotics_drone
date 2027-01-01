/*
 * Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * Layout Phase D1: this CA55-agent (C++) RPC header is now a thin shim over the canonical
 * cross-core wire ABI. The single source of truth is shared/rpc/openamp_rpc_wire.h (compiles
 * under both C and C++); the CR8 firmware client header includes the same file. ABI validated
 * by tools/check-rpc-wire-abi.py. Do NOT redefine PX4_RPC_MAGIC / px4_rpc_header here.
 */
#pragma once

#include "../../../../shared/rpc/openamp_rpc_wire.h"
