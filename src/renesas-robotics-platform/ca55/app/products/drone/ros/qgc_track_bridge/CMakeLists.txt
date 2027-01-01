cmake_minimum_required(VERSION 3.16)
project(qgc_track_bridge CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# The vendored MAVLink C library (auto-generated headers) trips
# -Waddress-of-packed-member on aarch64 GCC and uses anonymous structs
# inside packed unions (non-standard C++). Quiet those so we can still
# keep -Wall/-Wextra/-Wpedantic for our own code.
if(CMAKE_COMPILER_IS_GNUCXX)
  add_compile_options(-Wno-address-of-packed-member -Wno-pedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rzv2h_perception_2d_msgs REQUIRED)
find_package(rzv2h_hri_msgs REQUIRED)
find_package(px4_follower REQUIRED)
find_package(px4_msgs REQUIRED)

include_directories(include)
# Vendored MAVLink C library lives at include/mavlink/. Headers can be
# pulled in via "mavlink/common/mavlink.h".

add_executable(qgc_track_bridge src/bridge_node.cpp)
ament_target_dependencies(qgc_track_bridge
  rclcpp std_msgs rzv2h_perception_2d_msgs rzv2h_hri_msgs px4_follower px4_msgs)

add_executable(rec_trigger src/rec_trigger_node.cpp)
ament_target_dependencies(rec_trigger rclcpp px4_msgs)

install(TARGETS qgc_track_bridge rec_trigger
        DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config tools
        DESTINATION share/${PROJECT_NAME}
        OPTIONAL)

# Don't install the vendored MAVLink headers — they're build-time only.

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_overlay_packet test/test_overlay_packet.cpp)
endif()

ament_package()
