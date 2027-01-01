
cmake_minimum_required(VERSION 3.16)
project(hil_ignition_plugin)

find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)

set(CMAKE_CXX_STANDARD 17)

add_library(hil_ignition_plugin SHARED HilIgnitionPlugin.cpp)
target_link_libraries(hil_ignition_plugin
  gz-sim8::gz-sim8
  gz-plugin2::gz-plugin2
  gz-transport13::gz-transport13
  gz-msgs10::gz-msgs10
)

# Install path (optional, user can use build dir)
install(TARGETS hil_ignition_plugin DESTINATION lib)
