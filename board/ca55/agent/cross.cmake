# Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
#
# SPDX-License-Identifier: BSD-3-Clause

# Run the Poky environment script if the path is provided.
# Check the cmake cache variable (explicit -D, forwarded by SuperBuild.cmake to ExternalProject
# subprocesses) first, then fall back to the inherited environment variable. The cache variable
# MUST be dereferenced whenever it is defined, or CMake reports it as an unused
# "manually-specified variable" (it would otherwise never be read when the env var -- always
# exported by compile.sh -- is also set).
set(POKY_ENV_SCRIPT "")
if(DEFINED POKY_ENVIRONMENT_SETUP)
  set(POKY_ENV_SCRIPT "${POKY_ENVIRONMENT_SETUP}")
elseif(DEFINED ENV{POKY_ENVIRONMENT_SETUP})
  set(POKY_ENV_SCRIPT "$ENV{POKY_ENVIRONMENT_SETUP}")
endif()
if(POKY_ENV_SCRIPT)
  if(NOT EXISTS "${POKY_ENV_SCRIPT}")
    message(FATAL_ERROR "Poky environment script not found: ${POKY_ENV_SCRIPT}")
  endif()
  execute_process(
    COMMAND /bin/bash -c "unset LD_LIBRARY_PATH; source '${POKY_ENV_SCRIPT}' >/dev/null 2>&1; env"
    OUTPUT_VARIABLE ENV_VARS
  )
  string(REGEX REPLACE "\n" ";" ENV_VARS_LIST "${ENV_VARS}")
  foreach(VAR_DEF ${ENV_VARS_LIST})
    string(REGEX MATCH "([^=]+)=(.*)" _ ${VAR_DEF})
    set(VAR_NAME ${CMAKE_MATCH_1})
    set(VAR_VALUE ${CMAKE_MATCH_2})
    set(ENV{${VAR_NAME}} "${VAR_VALUE}")
  endforeach()
  message(STATUS "Loaded Poky environment from ${POKY_ENV_SCRIPT}")
else()
  message(STATUS "POKY_ENVIRONMENT_SETUP not provided; assuming Poky variables are already in the environment")
endif()

# Debug prints to check environment variables
message(STATUS "CC: $ENV{CC}")
message(STATUS "CXX: $ENV{CXX}")

foreach(_required_var CC CXX SDKTARGETSYSROOT)
  if(NOT DEFINED ENV{${_required_var}})
    message(FATAL_ERROR "Required Poky environment variable ${_required_var} is not defined. Source the Poky setup script or set POKY_ENVIRONMENT_SETUP.")
  endif()
endforeach()

# Function to extract compiler and flags
function(extract_compiler_and_flags ENV_VAR COMPILER_VAR FLAGS_VAR)
  # Get the environment variable
  set(COMPILER_AND_FLAGS "$ENV{${ENV_VAR}}")

  # Debug print to check the value of the environment variable
  message(STATUS "${ENV_VAR}: ${COMPILER_AND_FLAGS}")

  # Use string separation to extract compiler and flags
  separate_arguments(COMPILER_AND_FLAGS_LIST UNIX_COMMAND "${COMPILER_AND_FLAGS}")
  list(GET COMPILER_AND_FLAGS_LIST 0 COMPILER_EXEC)
  list(REMOVE_AT COMPILER_AND_FLAGS_LIST 0)
  string(REPLACE ";" " " COMPILER_FLAGS "${COMPILER_AND_FLAGS_LIST}")

  # Set the output variables
  set(${COMPILER_VAR} "${COMPILER_EXEC}" PARENT_SCOPE)
  set(${FLAGS_VAR} "${COMPILER_FLAGS}" PARENT_SCOPE)
endfunction()

# Extract CC and its flags
extract_compiler_and_flags("CC" ENV_CC_COMPILER ENV_CC_FLAGS)

# Extract CXX and its flags
extract_compiler_and_flags("CXX" ENV_CXX_COMPILER ENV_CXX_FLAGS)

# Set compilers and sysroot
set(CMAKE_C_COMPILER "${ENV_CC_COMPILER}")
set(CMAKE_CXX_COMPILER "${ENV_CXX_COMPILER}")
set(CMAKE_SYSROOT "$ENV{SDKTARGETSYSROOT}")

# MICRO_XRCE_BUILD_DIR may be supplied by the caller (-D / cache) — the consume-platform build
# (build_platform_agent.sh) points it at the canonical SuperBuild output (build_micro_xrce_canonical).
# Only fall back when NOT provided. The legacy in-tree vendored build was removed in drone C2, so the
# fallback now points at the canonical product-local dir (matches build_platform_agent.sh's default) —
# never a dead submodule path. Without the if-guard this normal-variable set would SHADOW the caller's
# -D cache value and the agent core would link a stale FastDDS instead of the canonical one.
get_filename_component(CROSS_DIR "${CMAKE_CURRENT_LIST_DIR}" ABSOLUTE)
if(NOT MICRO_XRCE_BUILD_DIR)
  set(MICRO_XRCE_BUILD_DIR "${CROSS_DIR}/build_micro_xrce_canonical")
endif()
set(MICRO_XRCE_TEMP_INSTALL_DIR "${MICRO_XRCE_BUILD_DIR}/temp_install")

# Fail-fast (context-aware): the agent-consume configure sets MICRO_XRCE_REQUIRE_BUILT=ON, so a
# missing SuperBuild fails LOUDLY here instead of silently falling through to sysroot libs. The
# SuperBuild itself (helper) uses this SAME toolchain file while temp_install does NOT yet exist —
# it does NOT set the flag, so it is never tripped.
if(MICRO_XRCE_REQUIRE_BUILT AND NOT EXISTS "${MICRO_XRCE_TEMP_INSTALL_DIR}")
  message(FATAL_ERROR "Micro-XRCE SuperBuild not found at ${MICRO_XRCE_TEMP_INSTALL_DIR} — run build_platform_agent.sh build first")
endif()
list(APPEND CMAKE_PREFIX_PATH "${MICRO_XRCE_TEMP_INSTALL_DIR}")
if(EXISTS "${MICRO_XRCE_TEMP_INSTALL_DIR}")
  file(GLOB MICRO_XRCE_DEPENDENCY_DIRS "${MICRO_XRCE_TEMP_INSTALL_DIR}/*")
  foreach(_dep_dir ${MICRO_XRCE_DEPENDENCY_DIRS})
    if(IS_DIRECTORY "${_dep_dir}")
      list(APPEND CMAKE_PREFIX_PATH "${_dep_dir}")
    endif()
  endforeach()
endif()

# Restrict package/library/include lookups to the Poky sysroot and temp install tree
set(_FIND_ROOT_PATHS "$ENV{SDKTARGETSYSROOT}" "${CMAKE_SYSROOT}" "${MICRO_XRCE_TEMP_INSTALL_DIR}")
list(REMOVE_DUPLICATES _FIND_ROOT_PATHS)
set(CMAKE_FIND_ROOT_PATH "${_FIND_ROOT_PATHS}")
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)

# Set compilation and linker flags
set(CMAKE_C_FLAGS_INIT "${ENV_CC_FLAGS} $ENV{CFLAGS} $ENV{CPPFLAGS} -Wno-poison-system-directories")
set(CMAKE_CXX_FLAGS_INIT "${ENV_CXX_FLAGS} $ENV{CXXFLAGS} $ENV{CPPFLAGS} -Wno-maybe-uninitialized -Wno-poison-system-directories")
set(CMAKE_EXE_LINKER_FLAGS_INIT "$ENV{LDFLAGS}")

# Include directories and library directories from the sysroot
# Poky SDK uses lib64; the Docker/Ubuntu 24.04 sysroot uses lib/aarch64-linux-gnu — add both.
include_directories("$ENV{SDKTARGETSYSROOT}/usr/include")
link_directories("$ENV{SDKTARGETSYSROOT}/usr/lib64")
link_directories("$ENV{SDKTARGETSYSROOT}/usr/lib/aarch64-linux-gnu")
