cmake_minimum_required(VERSION 3.8)
project(rzv2h_follow_twist)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rzv2h_perception_2d_msgs REQUIRED)

add_executable(rzv2h_follow_twist_node src/rzv2h_follow_twist_node.cpp)
ament_target_dependencies(rzv2h_follow_twist_node
  rclcpp geometry_msgs rzv2h_perception_2d_msgs)

install(TARGETS rzv2h_follow_twist_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch OPTIONAL)
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config OPTIONAL)

ament_package()
