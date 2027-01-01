cmake_minimum_required(VERSION 3.16)
project(gesture_classifier CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rzv2h_human_pose_msgs REQUIRED)
find_package(rzv2h_hri_msgs REQUIRED)
# gesture_bridge: header-only tracker.hpp used by the SHM consumer path.
find_package(gesture_bridge REQUIRED)
# rzv2h_shm: canonical SHM ABI header (rzv2h_shm/pose_shm.hpp) — was a local copy, now consumed
# from the shared app/common/ros/sense/rzv2h_shm package (Phase 6a SHM ownership cleanup).
find_package(rzv2h_shm REQUIRED)

include_directories(include)

add_executable(classifier_node src/classifier_node.cpp)
ament_target_dependencies(classifier_node rclcpp std_msgs rzv2h_human_pose_msgs rzv2h_hri_msgs gesture_bridge rzv2h_shm)
# rt: required for shm_open / shm_unlink used by the SHM fast path.
target_link_libraries(classifier_node rt)

install(TARGETS classifier_node
        DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
        DESTINATION include/${PROJECT_NAME})

install(DIRECTORY launch config
        DESTINATION share/${PROJECT_NAME}
        OPTIONAL)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_rules test/test_rules.cpp)
  target_include_directories(test_rules PRIVATE include test)
endif()

ament_package()
