cmake_minimum_required(VERSION 3.5)
project(wheel_legged_urdf_pkg)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

# Install launch files
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# Install URDF, Meshes, Config and RViz
install(DIRECTORY urdf meshes rviz config worlds
  DESTINATION share/${PROJECT_NAME}
)

# Install package.xml
ament_package()
