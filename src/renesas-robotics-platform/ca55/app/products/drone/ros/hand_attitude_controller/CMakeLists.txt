cmake_minimum_required(VERSION 3.16)
project(hand_attitude_controller CXX)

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
find_package(px4_msgs REQUIRED)
find_package(std_msgs REQUIRED)
# rzv2h_shm: canonical SHM ABI header (rzv2h_shm/pose_shm.hpp) shared with the agent producer.
find_package(rzv2h_shm REQUIRED)

include_directories(include)

add_executable(hand_attitude_controller_node src/hand_attitude_node.cpp)
ament_target_dependencies(hand_attitude_controller_node rclcpp px4_msgs std_msgs rzv2h_shm)
# rt: shm_open used by the SHM consumer fast path.
target_link_libraries(hand_attitude_controller_node rt)

install(TARGETS hand_attitude_controller_node
        DESTINATION lib/${PROJECT_NAME})

install(PROGRAMS scripts/preflight_hand_attitude.py
        DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/
        DESTINATION include/${PROJECT_NAME})

install(DIRECTORY config
        DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # Pure-math / pure-FSM tests: header-only, no ROS / SHM linkage.
  ament_add_gtest(test_qd test/test_qd.cpp)
  target_include_directories(test_qd PRIVATE include)
  ament_add_gtest(test_geometry test/test_geometry.cpp)
  target_include_directories(test_geometry PRIVATE include)
  ament_add_gtest(test_state_machine test/test_state_machine.cpp)
  target_include_directories(test_state_machine PRIVATE include)
  ament_add_gtest(test_hard_fail test/test_hard_fail.cpp)
  target_include_directories(test_hard_fail PRIVATE include)
  ament_add_gtest(test_preflight test/test_preflight.cpp)
  target_include_directories(test_preflight PRIVATE include)
endif()

ament_package()
