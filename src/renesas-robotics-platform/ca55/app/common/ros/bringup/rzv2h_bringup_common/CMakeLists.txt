cmake_minimum_required(VERSION 3.16)
project(rzv2h_bringup_common)

find_package(ament_cmake REQUIRED)

# Skeleton metapackage (Phase 1): selection is driven by exec_depends in package.xml,
# consumed via `colcon --packages-up-to rzv2h_bringup_common`. Launch/config dirs are
# installed once they exist (later phases).
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/launch")
  install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
endif()
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/config")
  install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
endif()

ament_package()
