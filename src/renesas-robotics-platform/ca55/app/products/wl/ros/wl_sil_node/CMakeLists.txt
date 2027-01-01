cmake_minimum_required(VERSION 3.8)
project(wl_sil_node)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

# Product-owned source roots (WL firmware algorithms + Gazebo sim drivers) live in the WL repo.
# After the move into app/products/wl/ros, the old ../../../ relative paths no longer resolve —
# these MUST be supplied as cache vars by tools/build.sh from products/wl.yaml external_source_roots
# (-DWL_APP_ROOT / -DWL_SIM_DRIVERS_ROOT). The ../../../ fallback only serves a legacy in-WL-repo build.
if(NOT WL_APP_ROOT)
  set(WL_APP_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../src/app")
endif()
if(NOT WL_SIM_DRIVERS_ROOT)
  set(WL_SIM_DRIVERS_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../simulation/gazebo_drivers")
endif()
if(NOT EXISTS "${WL_APP_ROOT}/core/algorithms")
  message(FATAL_ERROR
    "wl_sil_node: WL_APP_ROOT has no core/algorithms: ${WL_APP_ROOT}\n"
    "  Pass -DWL_APP_ROOT=<wl_repo>/src/app (products/wl.yaml external_source_roots.WL_APP_ROOT).")
endif()
if(NOT EXISTS "${WL_SIM_DRIVERS_ROOT}")
  message(FATAL_ERROR
    "wl_sil_node: WL_SIM_DRIVERS_ROOT not found: ${WL_SIM_DRIVERS_ROOT}\n"
    "  Pass -DWL_SIM_DRIVERS_ROOT=<wl_repo>/simulation/gazebo_drivers.")
endif()
set(ALGO_SRC_DIR "${WL_APP_ROOT}")
set(SIM_DRIVERS_DIR "${WL_SIM_DRIVERS_ROOT}")

# Algorithm source files (only the ones needed for SIL)
# Note: dsp_math.h is header-only, no cpp file
set(ALGO_SOURCES
  ${ALGO_SRC_DIR}/core/algorithms/PIDController.cpp
  ${ALGO_SRC_DIR}/core/algorithms/MahonyFilter.cpp
  ${ALGO_SRC_DIR}/core/algorithms/Kinematics.cpp
  ${SIM_DRIVERS_DIR}/GazeboImu.cpp
  ${SIM_DRIVERS_DIR}/GazeboMotor.cpp
)

# Include directories
include_directories(
  ${ALGO_SRC_DIR}
  ${ALGO_SRC_DIR}/core
  ${ALGO_SRC_DIR}/drivers
  ${SIM_DRIVERS_DIR}
  ${SIM_DRIVERS_DIR}/..
)

# SIL Control Node executable
add_executable(sil_control_node
  src/sil_control_node.cpp
  ${ALGO_SOURCES}
)

# Add compile definitions for SIL mode
target_compile_definitions(sil_control_node PRIVATE
  USE_SIM_MOTORS
  SIL_MODE
)

# Mock FreeRTOS functions for PC build
target_compile_definitions(sil_control_node PRIVATE
  pdMS_TO_TICKS=
  vTaskDelayUntil=
  xTaskGetTickCount=
  portTICK_PERIOD_MS=1
)

ament_target_dependencies(sil_control_node
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  trajectory_msgs
  nav_msgs
)

install(TARGETS
  sil_control_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
