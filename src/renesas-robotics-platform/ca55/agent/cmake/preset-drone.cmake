# preset-drone.cmake — drone product configuration for CustomXRCEAgent
#
# Included by ca55/agent/CMakeLists.txt when RZV2H_PRODUCT=drone.
# Sets RZV2H_PLUGIN_TARGET and builds agent_plugin_drone (static lib).

# ── DRP-AI TVM SDK ────────────────────────────────────────────────────────────
if(NOT DEFINED RZV_DRP_TVM_DIR)
  set(RZV_DRP_TVM_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../../rzv_drp-ai_tvm"
      CACHE PATH "Path to rzv_drp-ai_tvm with pre-built V2H runtime")
endif()
set(_DRP_RUNTIME_LIB_DIR "${RZV_DRP_TVM_DIR}/obj/build_runtime/v2h/lib")
if(NOT EXISTS "${_DRP_RUNTIME_LIB_DIR}/libmera2_runtime.so")
  message(FATAL_ERROR
    "DRP-AI runtime not found at ${_DRP_RUNTIME_LIB_DIR}. "
    "Clone rzv_drp-ai_tvm with pre-built V2H runtime or set -DRZV_DRP_TVM_DIR=<path>.")
endif()

# ── NEON FP16 flags ───────────────────────────────────────────────────────────
include(${CMAKE_CURRENT_SOURCE_DIR}/ai/neon_fp16.cmake OPTIONAL
        RESULT_VARIABLE _neon_fp16_found)
if(NOT _neon_fp16_found)
  set(NEON_FP16_FLAGS "")
endif()

# ── GStreamer / GLib (H.264 HW encoder → QGC stream) ──────────────────────────
# Poky SDK puts GStreamer/GLib in sysroot/usr/lib64. Resolve each lib by ABSOLUTE
# PATH via find_library so it propagates from the static plugin to the final
# executable without a fragile per-target link directory (product-external libs
# use absolute-path link items, fail-closed if missing). Native
# (no sysroot) falls back to pkg-config.
if(CMAKE_SYSROOT)
  set(_GST_INCS
    ${CMAKE_SYSROOT}/usr/include/gstreamer-1.0
    ${CMAKE_SYSROOT}/usr/include/glib-2.0
    ${CMAKE_SYSROOT}/usr/lib64/glib-2.0/include
    ${CMAKE_SYSROOT}/usr/lib/glib-2.0/include                    # arch fallback (Poky)
    ${CMAKE_SYSROOT}/usr/lib/aarch64-linux-gnu/glib-2.0/include  # multiarch (Docker/Ubuntu sysroot)
  )
  # Poky puts the libs in usr/lib64; the Docker/Ubuntu 24.04 sysroot uses multiarch usr/lib/aarch64-linux-gnu.
  set(_GST_SEARCH_DIRS ${CMAKE_SYSROOT}/usr/lib64 ${CMAKE_SYSROOT}/usr/lib
                       ${CMAKE_SYSROOT}/usr/lib/aarch64-linux-gnu)
  set(_GST_LIBS "")
  foreach(_l gstreamer-1.0 gstapp-1.0 gstbase-1.0 gstvideo-1.0 gobject-2.0 glib-2.0 jpeg)
    find_library(_GSTLIB_${_l} NAMES ${_l} NO_DEFAULT_PATH PATHS ${_GST_SEARCH_DIRS})
    if(NOT _GSTLIB_${_l})
      message(FATAL_ERROR
        "[preset-drone] required GStreamer/GLib lib '${_l}' not found under "
        "${_GST_SEARCH_DIRS} — the drone H.264 stream needs it. Check the Poky sysroot.")
    endif()
    list(APPEND _GST_LIBS ${_GSTLIB_${_l}})
  endforeach()
else()
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(GST REQUIRED gstreamer-1.0 gstreamer-app-1.0 gstreamer-base-1.0
                                 gstreamer-video-1.0 gobject-2.0 glib-2.0)
  set(_GST_INCS ${GST_INCLUDE_DIRS})
  set(_GST_LIBS ${GST_LINK_LIBRARIES} jpeg)
endif()

# ── AI include directories ─────────────────────────────────────────────────────
set(_AI_DIR "${CMAKE_CURRENT_SOURCE_DIR}/ai")
set(_AI_INCS
  ${_AI_DIR}
  ${_AI_DIR}/include
  # Canonical rzv2h_shm pose/hand SHM ABI (Option B): the producer owns
  # the header; ai_thread.cpp includes "rzv2h_shm/pose_shm.hpp" from here. The
  # drone gesture_classifier consumer keeps a byte-identical copy until it
  # migrates — drift is guarded at configure time below.
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${RZV_DRP_TVM_DIR}/apps/include
  ${RZV_DRP_TVM_DIR}/setup/include
  ${MICRO_XRCE_BUILD_DIR}/fastdds/src/fastdds/thirdparty/asio/asio/include
  ${_GST_INCS}
)

# ── rzv2h_shm SHM-ABI drift guard (consumer copy still in the product repo) ────
# Optional: point RZV2H_GESTURE_SHM_CONSUMER at the drone gesture_classifier's
# pose_shm.hpp to assert it has not drifted from the platform canonical. Off by
# default so the platform builds standalone (no product-repo dependency).
if(RZV2H_GESTURE_SHM_CONSUMER)
  execute_process(
    COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/check-pose-shm-drift.sh
            "${RZV2H_GESTURE_SHM_CONSUMER}"
    RESULT_VARIABLE _shm_drift_res OUTPUT_VARIABLE _shm_drift_out ERROR_VARIABLE _shm_drift_err)
  if(NOT _shm_drift_res EQUAL 0)
    message(FATAL_ERROR "rzv2h_shm pose ABI drift:\n${_shm_drift_out}${_shm_drift_err}")
  endif()
  message(STATUS "[preset-drone] rzv2h_shm drift guard: PASS (${RZV2H_GESTURE_SHM_CONSUMER})")
endif()

# ── Shared DRP-AI runtime wrapper (Phase 8a-i de-dup) ─────────────────────────
# MeraDrpRuntimeWrapper + PreRuntimeV2H now live once in ca55/app/common/ai/rzv2h_drpai_runtime and are
# compiled there (added as a subdir), not duplicated in ai/. Pass the TVM/DRP-AI/spdlog build includes.
set(RZV2H_DRPAI_BUILD_INCLUDES
  ${_AI_DIR}/include
  ${RZV_DRP_TVM_DIR}/apps/include
  ${RZV_DRP_TVM_DIR}/setup/include
  ${MICRO_XRCE_BUILD_DIR}/fastdds/src/fastdds/thirdparty/asio/asio/include   # mera_runtime.h → asio.hpp
  ${MICRO_XRCE_BUILD_DIR}/spdlog/src/spdlog/include
)
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../app/common/ai/rzv2h_drpai_runtime
                 ${CMAKE_BINARY_DIR}/rzv2h_drpai_runtime)

# ── Target: agent_plugin_drone ────────────────────────────────────────────────
# Static lib: drone-specific AI (YOLOv8 + hand landmark + GStreamer H.264 stream).
# Links CustomXRCEAgent_core; drone executable links only this target.
add_library(agent_plugin_drone STATIC
  plugins/drone/agent_plugin_drone.cpp
  # #4 core/plugin split: PX4 RPC server + param converter (file/socket/clock/reboot RPC)
  # moved out of CustomXRCEAgent_core into this drone plugin; reached via agent_plugin_rpc_* hooks.
  core/px4_openamp_rpc_server.cpp
  core/param_converter.cpp
  # AI inference + camera pipeline (DRP-AI runtime wrapper comes from rzv2h_drpai_runtime)
  ai/ai_thread.cpp
  ai/camera_capture.cpp
  ai/obstacle_processor.cpp
  ai/yolo_detector.cpp
  ai/image_streamer.cpp
  # Drone-exclusive: hand landmark gesture recognition + GStreamer H.264 stream
  ai/hand_landmark_detector.cpp
  ai/yolox_hand_detector.cpp
  ai/gst_h264_streamer.cpp
)
target_link_libraries(agent_plugin_drone PRIVATE rzv2h_drpai_runtime)
target_include_directories(agent_plugin_drone PRIVATE ${_COMMON_INCS} ${_AI_INCS})
target_compile_definitions(agent_plugin_drone PRIVATE
  ENABLE_AI_CAMERA=1
  MERA_DRP_RUNTIME
  KDLDRPAI
)
if(NEON_FP16_FLAGS)
  target_compile_options(agent_plugin_drone PRIVATE ${NEON_FP16_FLAGS})
endif()
# _COMMON_LINK_DIRS only — for the shared agent/OpenAMP/XRCE libs linked by name
# (_COMMON_LIBS). Product-external DRP/GStreamer libs are NOT added here; they are
# absolute-path link items below so they propagate from this static plugin to the
# final executable (do not leak drone build state into _COMMON_*).
target_link_directories(agent_plugin_drone PRIVATE ${_COMMON_LINK_DIRS})

# DRP-AI runtime libs by ABSOLUTE PATH (propagate transitively from the static
# plugin to the executable; no per-target link dir, which would not reach the
# exe link step). libonnxruntime.so only exists in newer TVM builds — link if present.
set(_DRP_LIBS
  ${_DRP_RUNTIME_LIB_DIR}/libmera2_runtime.so
  ${_DRP_RUNTIME_LIB_DIR}/libmera2_plan_io.so
  ${_DRP_RUNTIME_LIB_DIR}/libdrp_tvm_rt.so
  ${_DRP_RUNTIME_LIB_DIR}/libdrp_rt.so
  ${_DRP_RUNTIME_LIB_DIR}/libacl_rt.so
  ${_DRP_RUNTIME_LIB_DIR}/libarm_compute.so
  ${_DRP_RUNTIME_LIB_DIR}/libarm_compute_core.so
  ${_DRP_RUNTIME_LIB_DIR}/libarm_compute_graph.so
)
if(EXISTS "${_DRP_RUNTIME_LIB_DIR}/libonnxruntime.so")
  list(APPEND _DRP_LIBS ${_DRP_RUNTIME_LIB_DIR}/libonnxruntime.so)
else()
  message(STATUS "[preset-drone] libonnxruntime.so not found — skipping (older TVM build)")
endif()

target_link_libraries(agent_plugin_drone PRIVATE
  ${_COMMON_LIBS}
  turbojpeg          # system lib, resolved on the default sysroot search path
  ${_DRP_LIBS}       # DRP-AI runtime (absolute paths)
  ${_GST_LIBS}       # GStreamer/GLib/jpeg (absolute paths, find_library above)
)
# rpath-link for link-time resolution of the DRP/GStreamer libs' own transitive
# NEEDED deps. INTERFACE so it reaches the final executable link (LINK_FLAGS /
# per-target link dirs do NOT propagate from a static lib).
target_link_options(agent_plugin_drone INTERFACE
  "-Wl,-rpath-link,${_DRP_RUNTIME_LIB_DIR}")
if(CMAKE_SYSROOT)
  target_link_options(agent_plugin_drone INTERFACE
    "-Wl,-rpath-link,${CMAKE_SYSROOT}/usr/lib64"
    "-Wl,-rpath-link,${CMAKE_SYSROOT}/usr/lib/aarch64-linux-gnu")  # multiarch (Docker/Ubuntu sysroot)
endif()

# Tell the parent CMakeLists which plugin to link into the final executable
set(RZV2H_PLUGIN_TARGET agent_plugin_drone)

# Per-project core overrides
set(RZV2H_CORE_COMPILE_DEFS "")  # default MAX_READ_WAIT applies

message(STATUS "[preset-drone] DRP-AI runtime: ${_DRP_RUNTIME_LIB_DIR}")

# ── Option-B L4: enable the rpmsg-logger fast-path (ADR-0006) ────────────────
# The gate TU is custom_agent.cpp (the EXECUTABLE target); the
# define is applied via RZV2H_AGENT_EXE_COMPILE_DEFS in the agent CMakeLists.
set(RZV2H_AGENT_EXE_COMPILE_DEFS CONFIG_RPMSG_LOGGER=1)
