# micro_xrce_client.cmake — platform helper for the canonical eProsima
# Micro-XRCE-DDS-Client (CR8 / FreeRTOS, custom-transport profile).
#
# rzv2h-platform owns the vendored Micro-XRCE-DDS-Client pin at
#   third_party/Micro-XRCE-DDS-Client   (eProsima, pinned by the platform gitlink)
# so every CR8 DDS consumer in the RZ/V2H family (WL today; arm/hand later) builds the
# SAME client version with the SAME profile, without re-cloning or re-pinning their own copy.
#
# Usage (consumer CMakeLists, when its CR8 DDS path is selected):
#   include(${PLATFORM_DIR}/cr8/dds/micro_xrce_client.cmake)
#   rzv2h_add_micro_xrce_client(
#       BINARY_DIR ${CMAKE_CURRENT_BINARY_DIR}/xrce_client
#       TOOLCHAIN  ${CMAKE_TOOLCHAIN_FILE}
#       BUILD_TYPE ${CMAKE_BUILD_TYPE})
#   # → defines IMPORTED targets: xrce_client (libmicroxrcedds_client.a) + microcdr (libmicrocdr.a)
#   target_link_libraries(<your_cr8_elf> PRIVATE xrce_client microcdr)
#
# NOTE: consumer adoption is a SEPARATE, gated step (clean ExternalProject reconfigure +
# archive/symbol parity for libmicroxrcedds_client.a / libmicrocdr.a, because ExternalProject
# caches the absolute SOURCE_DIR). See docs/cr8-platform-source-layout-plan.md (Phase C).

# Canonical client source dir (the platform-pinned submodule).
get_filename_component(RZV2H_MICRO_XRCE_CLIENT_SRC
    "${CMAKE_CURRENT_LIST_DIR}/../../third_party/Micro-XRCE-DDS-Client" ABSOLUTE)

# Recommended build profile for the CR8 custom-transport DDS path (matches the validated
# WL configuration: static libs, custom transport only, POSIX platform, no extra profiles).
set(RZV2H_MICRO_XRCE_CLIENT_CMAKE_ARGS
    -DBUILD_SHARED_LIBS=OFF
    -DUCLIENT_PIC=OFF
    -DUCLIENT_SUPERBUILD=ON
    -DUCLIENT_BUILD_TESTS=OFF
    -DUCLIENT_BUILD_EXAMPLES=OFF
    -DUCLIENT_PROFILE_UDP=OFF
    -DUCLIENT_PROFILE_TCP=OFF
    -DUCLIENT_PROFILE_SERIAL=OFF
    -DUCLIENT_PROFILE_DISCOVERY=OFF
    -DUCLIENT_PROFILE_CUSTOM_TRANSPORT=ON
    -DUCLIENT_PROFILE_MULTITHREAD=OFF
    -DUCLIENT_PROFILE_SHARED_MEMORY=OFF
    -DUCLIENT_PLATFORM_POSIX=ON
    -DUCLIENT_VERBOSE_MESSAGE=OFF
    CACHE INTERNAL "rzv2h Micro-XRCE-DDS-Client CR8 build profile")

function(rzv2h_add_micro_xrce_client)
    set(_opts)
    set(_one BINARY_DIR TOOLCHAIN BUILD_TYPE)
    set(_multi)
    cmake_parse_arguments(MXC "${_opts}" "${_one}" "${_multi}" ${ARGN})

    if(NOT MXC_BINARY_DIR)
        message(FATAL_ERROR "rzv2h_add_micro_xrce_client: BINARY_DIR is required")
    endif()
    if(NOT EXISTS "${RZV2H_MICRO_XRCE_CLIENT_SRC}/CMakeLists.txt")
        message(FATAL_ERROR
            "rzv2h_add_micro_xrce_client: client source missing at "
            "${RZV2H_MICRO_XRCE_CLIENT_SRC} — run 'git submodule update --init --recursive' "
            "in rzv2h-platform.")
    endif()

    include(ExternalProject)
    set(_xrce_lib "${MXC_BINARY_DIR}/lib/libmicroxrcedds_client.a")
    set(_ucdr_lib "${MXC_BINARY_DIR}/lib/libmicrocdr.a")

    ExternalProject_Add(xrce_client_ext
        SOURCE_DIR    "${RZV2H_MICRO_XRCE_CLIENT_SRC}"
        BINARY_DIR    "${MXC_BINARY_DIR}"
        INSTALL_DIR   "${MXC_BINARY_DIR}"
        CMAKE_ARGS
            -DCMAKE_TOOLCHAIN_FILE=${MXC_TOOLCHAIN}
            -DCMAKE_BUILD_TYPE=${MXC_BUILD_TYPE}
            -DCMAKE_INSTALL_PREFIX=${MXC_BINARY_DIR}
            ${RZV2H_MICRO_XRCE_CLIENT_CMAKE_ARGS}
        BUILD_BYPRODUCTS "${_xrce_lib}" "${_ucdr_lib}"
        LOG_CONFIGURE ON LOG_BUILD ON)

    add_library(xrce_client STATIC IMPORTED GLOBAL)
    add_dependencies(xrce_client xrce_client_ext)
    set_target_properties(xrce_client PROPERTIES IMPORTED_LOCATION "${_xrce_lib}")

    add_library(microcdr STATIC IMPORTED GLOBAL)
    add_dependencies(microcdr xrce_client_ext)
    set_target_properties(microcdr PROPERTIES IMPORTED_LOCATION "${_ucdr_lib}")

    set(RZV2H_MICRO_XRCE_CLIENT_INCLUDE "${MXC_BINARY_DIR}/include" PARENT_SCOPE)
endfunction()
