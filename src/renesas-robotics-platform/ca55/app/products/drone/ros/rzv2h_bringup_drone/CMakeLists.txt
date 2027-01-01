cmake_minimum_required(VERSION 3.16)
project(rzv2h_bringup_drone)

find_package(ament_cmake REQUIRED)

if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/launch")
  install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
endif()
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/config")
  install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
endif()

# Folded gesture pipeline helper scripts (from the retired gesture_bringup package).
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/scripts")
  install(DIRECTORY scripts DESTINATION share/${PROJECT_NAME})
  install(PROGRAMS
    scripts/mock_gesture_publisher.py
    scripts/send_gesture.py
    scripts/e2e_smoke_test.py
    DESTINATION lib/${PROJECT_NAME})
endif()

ament_package()
