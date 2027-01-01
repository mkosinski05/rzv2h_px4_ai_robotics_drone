cmake_minimum_required(VERSION 3.8)
project(wl_follower)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rzv2h_perception_2d_msgs REQUIRED)

add_executable(wl_follower_node src/wl_follower_node.cpp)
ament_target_dependencies(wl_follower_node
  rclcpp geometry_msgs rzv2h_perception_2d_msgs)

install(TARGETS wl_follower_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch OPTIONAL)
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config OPTIONAL)

ament_package()
