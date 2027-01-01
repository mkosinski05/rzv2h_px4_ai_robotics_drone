cmake_minimum_required(VERSION 3.16)
project(gesture_controller)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(rzv2h_hri_msgs REQUIRED)
find_package(drone_gesture_msgs REQUIRED)

add_executable(gesture_controller_node
  src/gesture_controller_node.cpp
  src/controller_node.cpp
)
target_include_directories(gesture_controller_node PRIVATE src)
ament_target_dependencies(gesture_controller_node
  rclcpp std_msgs std_srvs geometry_msgs px4_msgs rzv2h_hri_msgs drone_gesture_msgs
)

install(TARGETS gesture_controller_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
