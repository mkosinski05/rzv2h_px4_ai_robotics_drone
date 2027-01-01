cmake_minimum_required(VERSION 3.8)
project(rzv2h_chassis_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(rzv2h_chassis_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)

# ── Core library (no rclcpp deps; uses ROS msg types only) ───────────
add_library(${PROJECT_NAME}_core STATIC
  src/cmd_bridge.cpp
  src/odom_to_tf.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME}_core
  geometry_msgs
  nav_msgs
  tf2
  tf2_geometry_msgs
  rzv2h_chassis_msgs
)

# ── cmd_bridge_node ─────────────────────────────────────────────────
add_executable(cmd_bridge_node src/cmd_bridge_node.cpp)
target_link_libraries(cmd_bridge_node ${PROJECT_NAME}_core)
ament_target_dependencies(cmd_bridge_node
  rclcpp geometry_msgs rzv2h_chassis_msgs diagnostic_msgs
)

# ── odom_to_tf_node ─────────────────────────────────────────────────
add_executable(odom_to_tf_node src/odom_to_tf_node.cpp)
target_link_libraries(odom_to_tf_node ${PROJECT_NAME}_core)
ament_target_dependencies(odom_to_tf_node
  rclcpp nav_msgs tf2_ros tf2_geometry_msgs
)

install(TARGETS
  ${PROJECT_NAME}_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS cmd_bridge_node odom_to_tf_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# ── Tests ────────────────────────────────────────────────────────────
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)

  ament_add_gtest(test_cmd_bridge test/test_cmd_bridge.cpp)
  target_link_libraries(test_cmd_bridge ${PROJECT_NAME}_core)

  ament_add_gtest(test_odom_to_tf test/test_odom_to_tf.cpp)
  target_link_libraries(test_odom_to_tf ${PROJECT_NAME}_core)

  add_launch_test(test/test_chassis_bridge.launch.py)

  # Phase 5A additions:
  add_launch_test(test/test_odom_to_tf_preserve_stamp.launch.py)
  add_launch_test(test/test_odom_to_tf_use_ros_now_stamp.launch.py)
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_core)
ament_export_dependencies(
  rclcpp geometry_msgs nav_msgs tf2 tf2_ros tf2_geometry_msgs
  rzv2h_chassis_msgs
)

ament_package()
