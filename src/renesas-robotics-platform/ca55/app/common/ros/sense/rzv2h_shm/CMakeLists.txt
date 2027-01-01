cmake_minimum_required(VERSION 3.16)
project(rzv2h_shm)

find_package(ament_cmake REQUIRED)

# Header-only: export include/ so consumers (gesture_classifier; later the agent) resolve
# "rzv2h_shm/pose_shm.hpp" via find_package(rzv2h_shm) + ament_target_dependencies.
install(DIRECTORY include/ DESTINATION include)
ament_export_include_directories(include)

ament_package()
