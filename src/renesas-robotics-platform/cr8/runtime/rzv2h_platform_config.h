/**
 * @file rzv2h_platform_config.h
 * @brief Platform-level feature flags for rzv2h-platform shared code.
 *
 * HOW TO ACTIVATE FLAGS — two supported methods (pick one per project):
 *
 * Method A — compiler -D flag (preferred for simplicity):
 *   Add to your project's CMakeLists.txt or compile.sh:
 *     -DCONFIG_RPMSG_LOGGER=1
 *     -DCONFIG_PX4_ENABLED=1    (optional; auto-derived from __PX4_FREERTOS)
 *
 * Method B — project config header injection via compiler -D:
 *   -DRZV2H_PROJECT_CONFIG_HEADER=\"rzv2h_px4_freertos_config.h\"
 *   then define flags in that header file.
 *   The header must be findable in your -I include path.
 *
 * Canonical flags:
 *   CONFIG_PX4_ENABLED    — build PX4/UART/RPC IO paths in syscalls.c.
 *                           Auto-derived from __PX4_FREERTOS (drone builds need
 *                           not set this explicitly if __PX4_FREERTOS is defined).
 *   CONFIG_RPMSG_LOGGER   — expose CFG_RPMSG_SVC_NAME2 = "rpmsg-logger-0"
 *                           (logger fast-path channel on vdev1, /dev/rpmsg2).
 *                           Drone: set. WL: do NOT set.
 *
 * Required include paths in project build:
 *   -I <platform>/cr8/runtime
 *   -I <platform>/cr8/openamp
 *   -I <platform>/cr8/freertos-port/portable/include
 */

#ifndef RZV2H_PLATFORM_CONFIG_H
#define RZV2H_PLATFORM_CONFIG_H

/* Method B: optional project config header */
#ifdef RZV2H_PROJECT_CONFIG_HEADER
#include RZV2H_PROJECT_CONFIG_HEADER
#endif

/* Compatibility shim: PX4 build system defines __PX4_FREERTOS for all
 * PX4/FreeRTOS targets. Existing drone projects need not add a new define. */
#if defined(__PX4_FREERTOS) && !defined(CONFIG_PX4_ENABLED)
#define CONFIG_PX4_ENABLED 1
#endif

#endif /* RZV2H_PLATFORM_CONFIG_H */
