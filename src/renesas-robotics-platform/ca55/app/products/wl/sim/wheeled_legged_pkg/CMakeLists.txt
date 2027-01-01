cmake_minimum_required(VERSION 3.8)
project(wheeled_legged_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

find_package(tf2_geometry_msgs REQUIRED)
# find_package(serial REQUIRED) # Remove if not used or install manually


find_package(std_msgs REQUIRED)

include_directories(include)

# Add executable
add_executable(wl_base_node 
  src/wl_base_node.cpp 
  src/robot_functions.cpp
)

target_include_directories(wl_base_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  src  # For local headers
)

ament_target_dependencies(wl_base_node 
  rclcpp 
  sensor_msgs
  geometry_msgs
  nav_msgs
  trajectory_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  std_msgs
)

# Install executable
install(TARGETS wl_base_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

ament_package()
