# freertos-port.cmake — shared FreeRTOS+POSIX shim consumption helper.
#
# The platform owns ONLY the POSIX shim (the FreeRTOS+POSIX wrapper sources + headers).
# Each PRODUCT keeps its own FreeRTOS kernel, the FSP Cortex-R8 port, and FreeRTOSConfig.h
# (per-project, e2studio-generated) — the helper never supplies those.
#
# Primary product-facing API:
#   include(<platform>/freertos-port/freertos-port.cmake)
#   rzv2h_attach_freertos_posix(<your_firmware_target>)
# It adds the explicit posix-shim/*.c sources + the include dirs TO the consumer target so the
# shim compiles in the product's own FreeRTOS/FSP/FreeRTOSConfig.h include context (a standalone
# static lib would lack that context — intentionally NOT the supported shape).
#
# Secondary API (headers/type-only consumption, e.g. when the product needs POSIX types but not
# the shim objects): link the INTERFACE target `rzv2h::freertos_posix_headers`.

get_filename_component(RZV2H_FREERTOS_PORT_DIR "${CMAKE_CURRENT_LIST_DIR}" ABSOLUTE)

# Include dirs — ORDER IS LOAD-BEARING: the platform portable wrappers MUST win over
# newlib/system headers, so portable/ comes before the generic include tree.
set(RZV2H_FREERTOS_POSIX_INCLUDE_DIRS
  ${RZV2H_FREERTOS_PORT_DIR}/portable/include
  ${RZV2H_FREERTOS_PORT_DIR}/portable
  ${RZV2H_FREERTOS_PORT_DIR}/include
  ${RZV2H_FREERTOS_PORT_DIR}/include/portable
  ${RZV2H_FREERTOS_PORT_DIR}/include/private
)
# NOTE: include/FreeRTOS_POSIX is intentionally NOT a direct -I dir. The shim headers are
# reached via the FreeRTOS_POSIX/ prefix (resolved through include/), and adding
# include/FreeRTOS_POSIX directly — combined with BEFORE below — would let the shim's minimal
# FreeRTOS_POSIX/sys/ioctl.h shadow a product's own <sys/ioctl.h> (e.g. PX4's board header that
# defines _IOC_*). A product wanting a specific shim header includes it by full path.

# Full POSIX shim source set (explicit list — the repo convention forbids globbing). The .c
# files are a cohesive unit (pthread/cond/mutex/etc. interdepend); consume all or none.
set(RZV2H_FREERTOS_POSIX_SOURCES
  ${RZV2H_FREERTOS_PORT_DIR}/posix-shim/FreeRTOS_POSIX_clock.c
  ${RZV2H_FREERTOS_PORT_DIR}/posix-shim/FreeRTOS_POSIX_mqueue.c
  ${RZV2H_FREERTOS_PORT_DIR}/posix-shim/FreeRTOS_POSIX_pthread.c
  ${RZV2H_FREERTOS_PORT_DIR}/posix-shim/FreeRTOS_POSIX_pthread_barrier.c
  ${RZV2H_FREERTOS_PORT_DIR}/posix-shim/FreeRTOS_POSIX_pthread_cond.c
  ${RZV2H_FREERTOS_PORT_DIR}/posix-shim/FreeRTOS_POSIX_pthread_mutex.c
  ${RZV2H_FREERTOS_PORT_DIR}/posix-shim/FreeRTOS_POSIX_sched.c
  ${RZV2H_FREERTOS_PORT_DIR}/posix-shim/FreeRTOS_POSIX_semaphore.c
  ${RZV2H_FREERTOS_PORT_DIR}/posix-shim/FreeRTOS_POSIX_timer.c
  ${RZV2H_FREERTOS_PORT_DIR}/posix-shim/FreeRTOS_POSIX_unistd.c
  ${RZV2H_FREERTOS_PORT_DIR}/posix-shim/FreeRTOS_POSIX_utils.c
)

# Primary API: attach the POSIX shim (sources + include dirs) to a product firmware target.
# Idempotent (guards against double-attach).
#
#   rzv2h_attach_freertos_posix(<target> [EXCLUDE_SOURCES <basename>...])
#
# EXCLUDE_SOURCES drops named shim .c files from THIS target's source set. It is FAIL-CLOSED:
# only an allowlisted basename may be excluded, and it must match exactly one source (a typo or
# stale name is a hard error, never a silent no-op). The allowlist is intentionally tiny — the
# shim .c files are a cohesive, interdependent unit; the ONLY safe-to-drop leaf is the unistd
# wrapper (sleep/usleep), which a PX4 product provides itself (board shim) and would otherwise
# duplicate-symbol against. WL and any default consumer pass no EXCLUDE_SOURCES → all 11.
function(rzv2h_attach_freertos_posix target)
  cmake_parse_arguments(_RFP "" "" "EXCLUDE_SOURCES" ${ARGN})
  if(NOT TARGET ${target})
    message(FATAL_ERROR "rzv2h_attach_freertos_posix: '${target}' is not a target")
  endif()
  get_target_property(_attached ${target} RZV2H_FREERTOS_POSIX_ATTACHED)
  if(_attached)
    return()
  endif()

  set(_RFP_ALLOWED_EXCLUDES FreeRTOS_POSIX_unistd.c)
  set(_RFP_SOURCES ${RZV2H_FREERTOS_POSIX_SOURCES})
  foreach(_ex IN LISTS _RFP_EXCLUDE_SOURCES)
    if(NOT _ex IN_LIST _RFP_ALLOWED_EXCLUDES)
      message(FATAL_ERROR "rzv2h_attach_freertos_posix: '${_ex}' is not an allowlisted excludable "
                          "source (allowed: ${_RFP_ALLOWED_EXCLUDES})")
    endif()
    set(_RFP_MATCH "")
    foreach(_s IN LISTS _RFP_SOURCES)
      get_filename_component(_b "${_s}" NAME)
      if(_b STREQUAL "${_ex}")
        set(_RFP_MATCH "${_s}")
      endif()
    endforeach()
    if(NOT _RFP_MATCH)
      message(FATAL_ERROR "rzv2h_attach_freertos_posix: EXCLUDE_SOURCES '${_ex}' matched no shim source")
    endif()
    list(REMOVE_ITEM _RFP_SOURCES "${_RFP_MATCH}")
  endforeach()

  target_sources(${target} PRIVATE ${_RFP_SOURCES})
  # BEFORE: the platform portable wrappers MUST resolve ahead of any pre-existing
  # product include dir (e.g. a not-yet-removed local src/freertos_posix) and ahead of
  # newlib/system headers. Plain PRIVATE appends and could let a local copy win.
  target_include_directories(${target} BEFORE PRIVATE ${RZV2H_FREERTOS_POSIX_INCLUDE_DIRS})
  set_target_properties(${target} PROPERTIES RZV2H_FREERTOS_POSIX_ATTACHED TRUE)
endfunction()

# Secondary API: include-dirs-only INTERFACE target for header/type-only consumers.
# NOTE: INTERFACE include dirs propagate to the consumer but cannot be forced ahead of the
# consumer's own PRIVATE dirs (no BEFORE on link-propagated includes). So this target does
# NOT guarantee precedence over a pre-existing local POSIX copy — header-only consumers must
# not carry a competing copy. When wrapper precedence matters, use rzv2h_attach_freertos_posix().
if(NOT TARGET rzv2h_freertos_posix_headers)
  add_library(rzv2h_freertos_posix_headers INTERFACE)
  target_include_directories(rzv2h_freertos_posix_headers INTERFACE
    ${RZV2H_FREERTOS_POSIX_INCLUDE_DIRS})
  add_library(rzv2h::freertos_posix_headers ALIAS rzv2h_freertos_posix_headers)
endif()
