/*
 * Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * RPC move PR-C: thin shim — the generic CR8 RPC client is platform-owned.
 * Canonical header: src/renesas-robotics-platform/cr8/rpc/openamp_rpc_client.h.
 * This shim keeps the px4-fork include paths ("rpc/openamp_rpc_client.h" via
 * RZV_WORKSPACE_ROOT/src and bare via RZV_WORKSPACE_ROOT/src/rpc) stable.
 */
#pragma once

#include "../renesas-robotics-platform/cr8/rpc/openamp_rpc_client.h"
