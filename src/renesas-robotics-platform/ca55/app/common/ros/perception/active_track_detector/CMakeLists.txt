cmake_minimum_required(VERSION 3.8)
project(active_track_detector)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Board's spdlog uses system fmt (no bundled headers)
add_compile_definitions(SPDLOG_FMT_EXTERNAL)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ── Build mode ────────────────────────────────────────────────────────
# Default: detection_bridge_node only (receives UDP from CustomXRCEAgent).
# Set BUILD_DETECTOR_NODE=ON to also build the standalone V4L2+DRP-AI node.
option(BUILD_DETECTOR_NODE
  "Build detector_node (standalone V4L2+DRP-AI YOLOv8; requires CA55_PREBUILT_DIR + TVM_INCLUDE_DIR)"
  OFF)

# ── DRP-AI TVM prebuilt location (used only when BUILD_DETECTOR_NODE=ON) ─
if(BUILD_DETECTOR_NODE)
  if(NOT CA55_PREBUILT_DIR)
    set(CA55_PREBUILT_DIR "$ENV{CA55_PREBUILT_DIR}")
  endif()
  if(NOT CA55_PREBUILT_DIR)
    get_filename_component(WS_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../.." ABSOLUTE)
    set(CA55_PREBUILT_DIR "${WS_ROOT}/third_party_bin")
  endif()

  set(DRP_LIB_DIR "${CA55_PREBUILT_DIR}/lib/aarch64")
  set(DRP_INC_DIR "${CA55_PREBUILT_DIR}/include")

  if(NOT EXISTS "${DRP_LIB_DIR}")
    message(FATAL_ERROR
      "BUILD_DETECTOR_NODE=ON but DRP-AI prebuilt libs not found at ${DRP_LIB_DIR}.\n"
      "Set -DCA55_PREBUILT_DIR=<path> or env CA55_PREBUILT_DIR.")
  endif()
  if(NOT EXISTS "${DRP_INC_DIR}")
    message(FATAL_ERROR
      "BUILD_DETECTOR_NODE=ON but DRP-AI prebuilt headers not found at ${DRP_INC_DIR}.\n"
      "Check CA55_PREBUILT_DIR layout: expected include/ subdirectory.")
  endif()

  # TVM framework headers (tvm/, dlpack/, dmlc/) — NOT in CA55_PREBUILT_DIR.
  # Point to ca55/agent/ai/include/ in the platform repo, or a standalone copy.
  # Example: -DTVM_INCLUDE_DIR=<platform>/ca55/agent/ai/include
  if(NOT TVM_INCLUDE_DIR)
    set(TVM_INCLUDE_DIR "$ENV{TVM_INCLUDE_DIR}")
  endif()
  if(NOT TVM_INCLUDE_DIR OR NOT EXISTS "${TVM_INCLUDE_DIR}/tvm/runtime/profiling.h")
    message(FATAL_ERROR
      "BUILD_DETECTOR_NODE=ON but TVM headers not found.\n"
      "Set -DTVM_INCLUDE_DIR=<rzv2h-platform>/ca55/agent/ai/include")
  endif()

  message(STATUS "BUILD_DETECTOR_NODE=ON")
  message(STATUS "  CA55_PREBUILT_DIR : ${CA55_PREBUILT_DIR}")
  message(STATUS "  TVM_INCLUDE_DIR   : ${TVM_INCLUDE_DIR}")

  # NEON FP16 flags (ARM aarch64, required for yolo post-processing)
  include(src/ai/neon_fp16.cmake OPTIONAL)
endif()

# ── ROS2 dependencies ─────────────────────────────────────────────────
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rzv2h_perception_2d_msgs REQUIRED)

# ── Detection Bridge: UDP → ROS2 (no DRP-AI dependency) ──────────────
# This is the default operating mode: CustomXRCEAgent runs V4L2+DRP-AI
# inference and sends results via UDP; this node bridges to ROS2 topics.
add_executable(detection_bridge_node
  src/detection_bridge_node.cpp
)
ament_target_dependencies(detection_bridge_node
  rclcpp
  std_msgs
  rzv2h_perception_2d_msgs
)
install(TARGETS detection_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

# ── Detector Node: standalone V4L2 + DRP-AI (optional) ───────────────
# Alternative to the bridge: run inference directly in the ROS2 process.
# Requires DRP-AI prebuilt runtime + TVM headers. Cross-compile only.
if(BUILD_DETECTOR_NODE)
  # Shared DRP-AI runtime wrapper (Phase 8a-i): MeraDrpRuntimeWrapper + PreRuntimeV2H come from the
  # platform lib app/common/ai/rzv2h_drpai_runtime (added as a subdir), not duplicated in src/ai.
  set(RZV2H_DRPAI_BUILD_INCLUDES ${TVM_INCLUDE_DIR} ${DRP_INC_DIR})
  add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../../ai/rzv2h_drpai_runtime
                   ${CMAKE_BINARY_DIR}/rzv2h_drpai_runtime)

  add_executable(detector_node
    src/detector_node.cpp
    src/ai/camera_capture.cpp
    src/ai/image_streamer.cpp
    src/ai/yolo_detector.cpp
  )
  target_include_directories(detector_node PRIVATE
    src/ai
    ${TVM_INCLUDE_DIR}
    ${DRP_INC_DIR}
  )
  target_link_directories(detector_node PRIVATE ${DRP_LIB_DIR})
  ament_target_dependencies(detector_node
    rclcpp
    std_msgs
    rzv2h_perception_2d_msgs
  )
  target_link_libraries(detector_node
    rzv2h_drpai_runtime
    drp_tvm_rt drp_rt mera2_runtime mera2_plan_io
    turbojpeg jpeg
    pthread
  )
  if(NEON_FP16_FLAGS)
    target_compile_options(detector_node PRIVATE ${NEON_FP16_FLAGS})
  endif()
  target_compile_definitions(detector_node PRIVATE
    MERA_DRP_RUNTIME KDLDRPAI)
  install(TARGETS detector_node
    DESTINATION lib/${PROJECT_NAME}
  )
endif()

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/launch")
  install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)
endif()
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/config")
  install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
endif()

ament_package()
