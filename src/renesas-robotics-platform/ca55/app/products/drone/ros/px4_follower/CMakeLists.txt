cmake_minimum_required(VERSION 3.16)
project(px4_follower)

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
find_package(rzv2h_perception_2d_msgs REQUIRED)
find_package(rzv2h_hri_msgs REQUIRED)
find_package(rzv2h_follow_core REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  srv/SetFollowEnable.srv
  DEPENDENCIES std_msgs
)

# Phase 5: guidance/camera_model math now comes from rzv2h_follow_core (app/common/ros/control);
# the local guidance.cpp/camera_model.cpp were removed and src/{guidance,camera_model}.hpp are
# re-export shims into namespace px4_follower.
add_executable(px4_follower_node
  src/px4_follower_node.cpp
  src/follower_node.cpp
)
target_include_directories(px4_follower_node PRIVATE src)
ament_target_dependencies(px4_follower_node
  rclcpp std_msgs std_srvs geometry_msgs px4_msgs rzv2h_perception_2d_msgs rzv2h_hri_msgs rzv2h_follow_core
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(px4_follower_node "${cpp_typesupport_target}")

install(TARGETS px4_follower_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS scripts/engage_centering.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
