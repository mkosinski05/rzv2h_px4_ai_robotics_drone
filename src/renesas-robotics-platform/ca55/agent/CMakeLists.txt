cmake_minimum_required(VERSION 3.16 FATAL_ERROR)
project(CustomXRCEAgent VERSION 1.0.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# Required by check-product-flag-leak.py (CI authoritative gate)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON CACHE BOOL "" FORCE)

# ── Python 3.6+ (configure-time leak check) ──────────────────────────────────
find_package(Python3 REQUIRED COMPONENTS Interpreter)
# stdlib-only scripts; fail loudly on ancient Python
if(Python3_VERSION VERSION_LESS "3.6")
  message(FATAL_ERROR "Python 3.6+ required (found ${Python3_VERSION})")
endif()

# ── Micro-XRCE-DDS-Agent build directory ─────────────────────────────────────
# Override via -DMICRO_XRCE_BUILD_DIR=<path> if the agent was built elsewhere.
if(NOT DEFINED MICRO_XRCE_BUILD_DIR)
  # Default: co-located Micro-XRCE-DDS-Agent (WL repo layout after vcstool swap)
  set(MICRO_XRCE_BUILD_DIR
      "${CMAKE_CURRENT_SOURCE_DIR}/../../Micro-XRCE-DDS-Agent/build"
      CACHE PATH "Path to the Micro-XRCE-DDS-Agent build directory")
endif()
# Agent SOURCE dir — for the agent's PUBLIC headers (uxr/agent/transport/custom/CustomAgent.hpp),
# which live in the agent's own source include/ (NOT a fetched dep inside the build dir). In the
# legacy in-tree source/build layout the source is the build dir's parent; the consume-platform
# build (canonical source as a submodule, product-local build dir) supplies it explicitly with
# -DMICRO_XRCE_SRC_DIR=<canonical source>.
if(NOT DEFINED MICRO_XRCE_SRC_DIR)
  set(MICRO_XRCE_SRC_DIR "${MICRO_XRCE_BUILD_DIR}/.."
      CACHE PATH "Path to the Micro-XRCE-DDS-Agent SOURCE directory")
endif()
# NOTE: the existence check for libmicroxrcedds_agent.so is intentionally deferred to
# AFTER the cheap Python gates below, so the product-macro leak check and the
# rsc_table ABI drift check still run in lightweight CI without a SuperBuild present.

# ── Configure-time product-macro leak check ───────────────────────────────────
# core/ sources must NOT reference any product macro (WL_*, DRONE_*, ENABLE_AI_CAMERA).
# Routing is done by which plugin target is linked, never by ifdefs in core.
# Python path used as authoritative scanner; rg is a fast developer shortcut only.
set(_CORE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/core")
set(_LEAK_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/../../tools/scan-core-headers.py")
find_program(RG_EXECUTABLE rg)
if(RG_EXECUTABLE)
  set(_scan_cmd ${RG_EXECUTABLE} -n "\\b(WL_|DRONE_|ENABLE_AI_CAMERA)" "${_CORE_DIR}")
else()
  set(_scan_cmd ${Python3_EXECUTABLE} ${_LEAK_SCRIPT} "${_CORE_DIR}")
endif()
execute_process(COMMAND ${_scan_cmd}
  RESULT_VARIABLE _leak_result
  OUTPUT_VARIABLE _leak_lines
  ERROR_QUIET)
# rg/grep: exit 0 = match found (FAIL), exit 1 = no match (PASS)
if(NOT _leak_result EQUAL 1)
  message(FATAL_ERROR
    "core/ leaks product macros (WL_*, DRONE_*, ENABLE_AI_CAMERA):\n${_leak_lines}")
endif()

# ── Configure-time rsc_table reset_epoch ABI drift check (Phase C0.1) ─────────
# All rsc_table.h copies must agree on the B2 shared-ABI signature (reset_epoch@0x70,
# cr8_reset_ack_epoch@0x74, rpmsg_vdev.status@0x44, sizeof 0x78, PA/map/vdev consts,
# both compiler branches). The in-header RSCTBL_STATIC_ASSERTs prove the COMPILED
# layout per copy; this catches cross-copy drift before the build. (exit 0 = PASS.)
set(_RSCTBL_ABI_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/../../tools/check-rsctbl-abi.py")
execute_process(COMMAND ${Python3_EXECUTABLE} ${_RSCTBL_ABI_SCRIPT}
  RESULT_VARIABLE _rsctbl_result
  OUTPUT_VARIABLE _rsctbl_out
  ERROR_VARIABLE _rsctbl_err)
if(NOT _rsctbl_result EQUAL 0)
  message(FATAL_ERROR
    "rsc_table.h reset_epoch ABI drift (tools/check-rsctbl-abi.py):\n${_rsctbl_out}${_rsctbl_err}")
endif()
message(STATUS "rsc_table reset_epoch ABI drift check: PASS")

# ── Micro-XRCE-DDS-Agent presence (deferred past the cheap Python gates above) ─
# Heavy dependency: only required for the actual agent build, not for the static
# CI gates. Lightweight CI (leak + ABI drift) runs without a SuperBuild present.
if(NOT EXISTS "${MICRO_XRCE_BUILD_DIR}/libmicroxrcedds_agent.so")
  message(FATAL_ERROR
    "Micro-XRCE-DDS-Agent not found at ${MICRO_XRCE_BUILD_DIR}. "
    "Build it first or set -DMICRO_XRCE_BUILD_DIR=<path>.")
endif()

# ── Common include/link/lib vars — defined BEFORE product preset ──────────────
# Preset files use these variables to build plugin targets. If the preset is
# included before these are set, the plugin targets get empty lists.
set(_COMMON_INCS
  ${CMAKE_CURRENT_SOURCE_DIR}/core
  # shared OpenAMP config (OpenAMP_RPMsg_cfg.h) + platform config
  # (rzv2h_platform_config.h) — let the agent build standalone from the platform
  # tree without a product-repo include layout (C1 prerequisite).
  # Layout Phase F1: the CR8 trees moved bridge/{openamp,runtime} -> cr8/{openamp,runtime}.
  ${CMAKE_CURRENT_SOURCE_DIR}/../../cr8/openamp
  ${CMAKE_CURRENT_SOURCE_DIR}/../../cr8/runtime
  # platform repo root. NOTE: rzv_sdram_layout.h (product src/soc_platform/, formerly src/platform/) is
  # only needed when the logger fast-path compiles (CFG_RPMSG_SVC_NAME2); that product adds its
  # src/soc_platform to the agent -I then — not reachable here in the standalone agent build.
  ${CMAKE_CURRENT_SOURCE_DIR}/../..
  # Micro-XRCE-DDS-Agent headers
  ${MICRO_XRCE_BUILD_DIR}/include
  # Agent public headers (uxr/agent/transport/custom/CustomAgent.hpp) live in the
  # agent SOURCE include/ dir — needed by custom_agent.cpp. Decoupled from the build dir
  # so the canonical source (submodule) + a separate product-local build dir both work.
  ${MICRO_XRCE_SRC_DIR}/include
  ${MICRO_XRCE_BUILD_DIR}/fastcdr/src/fastcdr/include
  ${MICRO_XRCE_BUILD_DIR}/fastcdr/src/fastcdr-build/include
  ${MICRO_XRCE_BUILD_DIR}/fastdds/src/fastdds/include
  ${MICRO_XRCE_BUILD_DIR}/fastdds/src/fastdds-build/include
  ${MICRO_XRCE_BUILD_DIR}/spdlog/src/spdlog/include
  ${MICRO_XRCE_BUILD_DIR}/foonathan_memory/src/foonathan_memory/include
  # Sysroot (cross-build)
  ${CMAKE_SYSROOT}/usr/include
  ${CMAKE_SYSROOT}/usr/include/openamp
  ${CMAKE_SYSROOT}/usr/include/libmetal
)
set(_COMMON_LINK_DIRS
  ${MICRO_XRCE_BUILD_DIR}
  ${MICRO_XRCE_BUILD_DIR}/fastcdr/src/fastcdr-build/src/cpp
  ${MICRO_XRCE_BUILD_DIR}/fastdds/src/fastdds-build/src/cpp
  ${MICRO_XRCE_BUILD_DIR}/spdlog/src/spdlog-build
  ${MICRO_XRCE_BUILD_DIR}/foonathan_memory/src/foonathan_memory-build/src
)
set(_COMMON_LIBS
  microxrcedds_agent
  fastdds
  fastcdr
  spdlog
  foonathan_memory-0.7.3
  open_amp
  metal
  pthread
  rt
  dl
)

# ── Product preset ────────────────────────────────────────────────────────────
# Select via -DRZV2H_PRODUCT=drone|wl  (default: drone)
# Included AFTER common vars so preset files can reference _COMMON_INCS etc.
set(RZV2H_PRODUCT "drone" CACHE STRING "Product variant (drone|wl)")
set_property(CACHE RZV2H_PRODUCT PROPERTY STRINGS drone wl)
if(RZV2H_PRODUCT STREQUAL "drone")
  include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/preset-drone.cmake)
elseif(RZV2H_PRODUCT STREQUAL "wl")
  include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/preset-wl.cmake)
else()
  message(FATAL_ERROR
    "Unknown RZV2H_PRODUCT='${RZV2H_PRODUCT}'. Must be 'drone' or 'wl'.")
endif()

# ── Target: CustomXRCEAgent_core ──────────────────────────────────────────────
# Static lib: RPMsg/OpenAMP transport, RPC server, XRCE-DDS agent runtime.
# No main(), no AI, no GStreamer, no TVM, no product macros.
# IMPORTANT: do NOT glob *.c *.cpp — see core/PORTING.md for the explicit list.
# #4 core/plugin split: px4_openamp_rpc_server.cpp + param_converter.cpp are PX4/drone-specific
# and now live in agent_plugin_drone (preset-drone.cmake), reached via the agent_plugin_rpc_*
# hooks. Core stays product-neutral (is_rpc_message + rpc/openamp_rpc.h wire ABI remain here).
add_library(CustomXRCEAgent_core STATIC
  core/helper.c
  core/rz_rproc.c
  core/platform_info.c
  core/rz_init.c
  core/agent_plugin_noop.c          # weak fallback hooks (incl. RPC no-ops)
)
target_include_directories(CustomXRCEAgent_core PUBLIC ${_COMMON_INCS})
target_link_directories(CustomXRCEAgent_core PRIVATE ${_COMMON_LINK_DIRS})
target_link_libraries(CustomXRCEAgent_core PRIVATE ${_COMMON_LIBS})
# Per-project overrides (e.g. MAX_READ_WAIT) go in the product preset file.
if(DEFINED RZV2H_CORE_COMPILE_DEFS)
  target_compile_definitions(CustomXRCEAgent_core PRIVATE ${RZV2H_CORE_COMPILE_DEFS})
endif()

# ── Target: agent_plugin_drone / agent_plugin_wl ─────────────────────────────
# Defined in the included preset file (cmake/preset-drone.cmake or preset-wl.cmake).
# The preset sets RZV2H_PLUGIN_TARGET to the chosen plugin library name.

# ── Target: CustomXRCEAgent (final product executable) ───────────────────────
# custom_agent.cpp contains main() and calls the plugin hooks. It is compiled
# as part of the executable (not as a library object) so CMake can find main().
# The plugin's strong hook definitions override the weak no-ops in core because
# custom_agent.cpp directly calls agent_plugin_*(), which forces the linker to
# resolve them — no --whole-archive needed. This now includes the #4 RPC hooks
# (agent_plugin_rpc_init/enqueue/shutdown); the post-build nm gate below proves
# the strong drone defs (and the moved PX4 RPC server) actually linked, and that
# the WL binary carries none of that PX4 code.
add_executable(CustomXRCEAgent
  core/custom_agent.cpp
)
target_include_directories(CustomXRCEAgent PRIVATE ${_COMMON_INCS})
# Option-B D1: the logger gate is decided in
# custom_agent.cpp — a TU of THIS EXECUTABLE, not of the core lib or the plugin.
# Presets run before add_executable, so they request executable-target defines via
# this variable (preset-drone sets CONFIG_RPMSG_LOGGER=1 at the L4 enable step).
if(DEFINED RZV2H_AGENT_EXE_COMPILE_DEFS)
  target_compile_definitions(CustomXRCEAgent PRIVATE ${RZV2H_AGENT_EXE_COMPILE_DEFS})
endif()
# Link directories must be set on the executable: PRIVATE on a static lib does
# NOT propagate to the executable that links it (CMake by design).
target_link_directories(CustomXRCEAgent PRIVATE ${_COMMON_LINK_DIRS})
target_link_libraries(CustomXRCEAgent PRIVATE
  ${RZV2H_PLUGIN_TARGET}
  CustomXRCEAgent_core
)
# #4 core/plugin split gate: prove the PX4 RPC server linked into the
# drone binary (strong hook won) and is ABSENT from the WL binary. ${RZV2H_PRODUCT} is
# set by the parent (drone|wl). NM defaults to host nm (reads aarch64 ELF symbols fine);
# pass the cross nm if preferred.
add_custom_command(TARGET CustomXRCEAgent POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E env "NM=${CMAKE_NM}"
          bash ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/check-agent-rpc-split.sh
          $<TARGET_FILE:CustomXRCEAgent> ${RZV2H_PRODUCT}
  VERBATIM
  COMMENT "[#4] RPC core/plugin split nm gate (${RZV2H_PRODUCT})")
# Cross-build deploy hygiene: full-path link items (drone DRP/
# GStreamer libs, the SuperBuild FastDDS/spdlog/foonathan dirs) make CMake bake a
# build-tree RPATH into the ELF — host paths that don't exist on the board and
# leak the host layout. The board resolves libs via LD_LIBRARY_PATH=/home/root/
# agent_libs, never the build RPATH, so skip it; link-time resolution of the
# libs' transitive NEEDED deps stays covered by the -Wl,-rpath-link flags the
# plugin/build pass. The readelf guard (tools/check-agent-rpath.sh) enforces this.
set_target_properties(CustomXRCEAgent PROPERTIES
  OUTPUT_NAME "CustomXRCEAgent"
  SKIP_BUILD_RPATH TRUE)

# cr8_log_reader (standalone CR8-printf-over-RPMsg "cr8-log" reader) was removed:
# CR8/PX4 console is now read in real time over the P52 debug UART, and the drone
# CR8 firmware does not announce a "cr8-log" RPMsg endpoint, so the tool was defunct.
# (The .ulog flight-log fast-path over RPMsg — rpmsg-logger-1 — is unrelated and kept.)

# ── Build-time flag-leak check (local convenience; CI is authoritative) ───────
# Standalone target: invoke manually after a full build to scan compile_commands.json.
# Not wired into the default build to avoid circular dependency issues.
# CI runs this explicitly after configure+build — that is the authoritative gate.
add_custom_target(check_product_flag_leak
  COMMAND ${Python3_EXECUTABLE}
          ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/check-product-flag-leak.py
          ${CMAKE_BINARY_DIR}/compile_commands.json
          --product ${RZV2H_PRODUCT}
  VERBATIM
  COMMENT "check_product_flag_leak — invoke: cmake --build . --target check_product_flag_leak")

message(STATUS "=== CustomXRCEAgent build ===")
message(STATUS "  Product:       ${RZV2H_PRODUCT}")
message(STATUS "  Plugin target: ${RZV2H_PLUGIN_TARGET}")
message(STATUS "  XRCE build:    ${MICRO_XRCE_BUILD_DIR}")
