# Distributed under the OSI-approved BSD 3-Clause License.  See accompanying
# file Copyright.txt or https://cmake.org/licensing for details.

cmake_minimum_required(VERSION 3.5)

file(MAKE_DIRECTORY
  "/home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/px4"
  "/home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/px4/build/rzv"
  "/home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/Debug/px4_external-prefix"
  "/home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/Debug/px4_external-prefix/tmp"
  "/home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/Debug/px4_external-prefix/src/px4_external-stamp"
  "/home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/Debug/px4_external-prefix/src"
  "/home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/Debug/px4_external-prefix/src/px4_external-stamp"
)

set(configSubDirs )
foreach(subDir IN LISTS configSubDirs)
    file(MAKE_DIRECTORY "/home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/Debug/px4_external-prefix/src/px4_external-stamp/${subDir}")
endforeach()
if(cfgdir)
  file(MAKE_DIRECTORY "/home/zkmike/e2_studio/workspace/Drone/rzv2h_drone_px4_full_package_v2/rzv2h_drone_px4/Debug/px4_external-prefix/src/px4_external-stamp${cfgdir}") # cfgdir has leading slash
endif()
