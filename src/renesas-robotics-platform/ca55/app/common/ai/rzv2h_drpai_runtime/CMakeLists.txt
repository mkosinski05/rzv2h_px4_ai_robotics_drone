cmake_minimum_required(VERSION 3.16)
project(rzv2h_drpai_runtime CXX)

# Shared DRP-AI / TVM runtime wrapper — the byte-identical MeraDrpRuntimeWrapper + PreRuntimeV2H
# previously duplicated in ca55/agent/ai and active_track_detector/src/ai (Phase 8a-i de-dup).
# Added via add_subdirectory() by each consumer (the cross-compiled agent and the colcon detector),
# which sets RZV2H_DRPAI_BUILD_INCLUDES first — the TVM/DRP-AI SDK + spdlog headers needed to COMPILE
# these sources are product/board-supplied (vendored TVM in ca55/agent/ai/include, RZV_DRP_TVM_DIR
# apps/setup includes, spdlog from the XRCE SuperBuild). The lib EXPORTS only its own public headers +
# the MERA_DRP_RUNTIME/KDLDRPAI defs; consumers still link the DRP-AI runtime .so set
# (mera2_runtime/mera2_plan_io/drp_tvm_rt) at the executable, as before.
#
# Only PreRuntimeV2H.cpp is compiled (the V2H variant both consumers built); PreRuntime.cpp is the
# unused base variant, retained for parity but NOT compiled (neither consumer ever compiled it).

if(NOT DEFINED RZV2H_DRPAI_BUILD_INCLUDES)
  set(RZV2H_DRPAI_BUILD_INCLUDES "" CACHE STRING
      "Extra include dirs (TVM/DRP-AI SDK/spdlog) needed to compile the DRP-AI runtime wrapper")
endif()

add_library(rzv2h_drpai_runtime STATIC
  src/MeraDrpRuntimeWrapper.cpp
  src/PreRuntimeV2H.cpp)

target_compile_features(rzv2h_drpai_runtime PUBLIC cxx_std_17)
set_target_properties(rzv2h_drpai_runtime PROPERTIES POSITION_INDEPENDENT_CODE ON)

# Public: own headers (consumers #include "MeraDrpRuntimeWrapper.h" / "PreRuntime_V2H.h" / ...).
target_include_directories(rzv2h_drpai_runtime PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>")
# Build-only: TVM/DRP-AI/spdlog SDK includes (the public headers also include <tvm/...>; consumers
# already add these for their own AI sources, so PRIVATE here is sufficient for the lib's own TUs).
if(RZV2H_DRPAI_BUILD_INCLUDES)
  target_include_directories(rzv2h_drpai_runtime PRIVATE ${RZV2H_DRPAI_BUILD_INCLUDES})
endif()

# The DRP-AI runtime contract: both wrapper TUs require these (V2H accelerator path).
target_compile_definitions(rzv2h_drpai_runtime PUBLIC MERA_DRP_RUNTIME KDLDRPAI)
