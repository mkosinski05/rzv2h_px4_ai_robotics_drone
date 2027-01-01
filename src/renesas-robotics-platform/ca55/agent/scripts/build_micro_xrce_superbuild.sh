#!/usr/bin/env bash
# build_micro_xrce_superbuild.sh — platform-owned shared builder for the canonical
# Micro-XRCE-DDS-Agent SuperBuild (produces libmicroxrcedds_agent + FastDDS + FastCDR that the
# platform ca55/agent links against). Shared by all RZ/V2H products so the build logic does
# not diverge per-product.
#
# WHY THIS EXISTS (the build-logic unification):
#   Poky 3.1.31 ships CMake 3.16.5, but FastCDR/FastDDS (v3.6.1) require CMake >= 3.20. WL used to
#   `sed`-downgrade the dependency's cmake_minimum (a hack that mutates third-party source);
#   drone pre-built FastCDR with the system cmake. Both are unnecessary: drive the ENTIRE
#   SuperBuild with the host's system cmake (>= 3.20) PLUS the product's Poky cross-toolchain file.
#   Each ExternalProject sub-build (fastcdr, fastdds, the agent) inherits CMAKE_COMMAND = this
#   system cmake, so all satisfy the >= 3.20 requirement, while the toolchain file supplies the
#   aarch64 Poky cross compiler + sysroot. No sed, no dependency pre-build, no version patch.
#
#   Empirically validated 2026-06-03 in WL's Poky env (system cmake 3.28.3): FastCDR 2.2.7 +
#   FastDDS 3.6.1 build clean; the agent's `find_package(fastcdr 2.2.4 REQUIRED)` (NOT EXACT —
#   CMakeLists.txt:153) is satisfied by 2.2.7 under same-major compatibility.
#
# Inputs (env):
#   MICRO_XRCE_SRC          canonical Micro-XRCE-DDS-Agent source (the platform submodule)  [req]
#   MICRO_XRCE_BUILD_DIR    product-local build output dir                                  [req]
#   CMAKE_TOOLCHAIN_FILE    product cross.cmake (sources Poky via $POKY_ENVIRONMENT_SETUP)  [req]
#   POKY_ENVIRONMENT_SETUP  Poky env setup script (consumed by the toolchain file)          [req]
#   CMAKE_BUILD_TYPE        default RelWithDebInfo
#   SYSTEM_CMAKE            cmake >= 3.20 to drive the build (default: first cmake on /usr/local/bin:/usr/bin)
#   UAGENT_CMAKE_ARGS       extra cmake -D args (default: lib-only — no exe/tests/examples)
#   JOBS                    parallel build jobs (default: nproc/2)
#   CLEAN                   CLEAN=1 wipes MICRO_XRCE_BUILD_DIR first (REQUIRED for validation runs)
#
# VALIDATION NOTE: the "already built" short-circuit below makes day-to-day rebuilds cheap, but a
# unification VALIDATION run (Step 2 WL / Step 3 drone) MUST start from an empty build dir so the
# whole dependency graph is re-fetched + re-built — pass CLEAN=1 (or rm -rf the dir) for those.
#
# Output: $MICRO_XRCE_BUILD_DIR/libmicroxrcedds_agent.so + temp_install/{fastcdr-*,fastdds-*}/lib
set -euo pipefail

MICRO_XRCE_SRC="${MICRO_XRCE_SRC:?set MICRO_XRCE_SRC to the canonical Micro-XRCE-DDS-Agent source}"
MICRO_XRCE_BUILD_DIR="${MICRO_XRCE_BUILD_DIR:?set MICRO_XRCE_BUILD_DIR (product-local output)}"
CMAKE_TOOLCHAIN_FILE="${CMAKE_TOOLCHAIN_FILE:?set CMAKE_TOOLCHAIN_FILE to the product cross.cmake}"
# POKY_ENVIRONMENT_SETUP is OPTIONAL: empty = Docker/custom mode (CC/CXX/SDKTARGETSYSROOT already in
# env; the toolchain file reads them directly). Non-empty = Poky SDK mode (toolchain file sources it).
POKY_ENVIRONMENT_SETUP="${POKY_ENVIRONMENT_SETUP:-}"
CMAKE_BUILD_TYPE="${CMAKE_BUILD_TYPE:-RelWithDebInfo}"
JOBS="${JOBS:-$(( $(nproc)/2 ))}"; [ "$JOBS" -ge 1 ] 2>/dev/null || JOBS=1
# Lib-only by default: ca55/agent links the lib + FastDDS/FastCDR; it needs no agent exe/examples.
UAGENT_CMAKE_ARGS="${UAGENT_CMAKE_ARGS:- -DUAGENT_BUILD_TESTS=OFF -DUAGENT_BUILD_USAGE_EXAMPLES=OFF -DUAGENT_P2P_PROFILE=OFF -DUAGENT_SOCKETCAN_PROFILE=OFF -DUAGENT_BUILD_EXECUTABLE=OFF}"
MICRO_XRCE_TEMP_INSTALL_DIR="$MICRO_XRCE_BUILD_DIR/temp_install"

log(){ echo "[xrce-superbuild] $*"; }
die(){ echo "[xrce-superbuild] ERROR: $*" >&2; exit 1; }

[ -f "$MICRO_XRCE_SRC/CMakeLists.txt" ] || die "canonical source not found at $MICRO_XRCE_SRC (init the platform submodule: git submodule update --init --recursive)"
[ -f "$CMAKE_TOOLCHAIN_FILE" ]          || die "toolchain file not found: $CMAKE_TOOLCHAIN_FILE"
if [ -n "$POKY_ENVIRONMENT_SETUP" ]; then
  [ -f "$POKY_ENVIRONMENT_SETUP" ] || die "Poky env setup not found: $POKY_ENVIRONMENT_SETUP"
  log "toolchain: Poky SDK env $POKY_ENVIRONMENT_SETUP"
elif [ -n "${CC:-}" ] && [ -n "${CXX:-}" ] && [ -n "${SDKTARGETSYSROOT:-}" ]; then
  log "toolchain: Docker/custom (CC=$CC SDKTARGETSYSROOT=$SDKTARGETSYSROOT) — no Poky env to source"
else
  die "no toolchain: set POKY_ENVIRONMENT_SETUP (Poky SDK) or CC/CXX/SDKTARGETSYSROOT (Docker build)"
fi

# Resolve a system cmake >= 3.20 (NOT Poky's 3.16.5). Search /usr/local/bin:/usr/bin first.
SYSTEM_CMAKE="${SYSTEM_CMAKE:-$(PATH="/usr/local/bin:/usr/bin:$PATH" command -v cmake || true)}"
[ -x "$SYSTEM_CMAKE" ] || die "system cmake not found (set SYSTEM_CMAKE to a cmake >= 3.20)"
cmake_ver="$("$SYSTEM_CMAKE" --version | head -1 | grep -oE '[0-9]+\.[0-9]+\.[0-9]+' | head -1)"
cmake_major="${cmake_ver%%.*}"; cmake_minor="$(echo "$cmake_ver" | cut -d. -f2)"
{ [ "$cmake_major" -gt 3 ] || { [ "$cmake_major" -eq 3 ] && [ "$cmake_minor" -ge 20 ]; }; } \
  || die "SYSTEM_CMAKE ($SYSTEM_CMAKE) is $cmake_ver; FastCDR/FastDDS need >= 3.20"

if [ "${CLEAN:-0}" = 1 ] && [ -d "$MICRO_XRCE_BUILD_DIR" ]; then
  log "CLEAN=1 — wiping $MICRO_XRCE_BUILD_DIR for a from-scratch (validation) build"
  rm -rf "$MICRO_XRCE_BUILD_DIR"
fi

# "already built" skips the BUILD but NOT the validation: the closure assertions below ALWAYS run,
# so a stale/split build tree (e.g. a pre-fork-fix tree with a bundled FastCDR 2.3.5) re-invoked
# WITHOUT CLEAN=1 is still caught rather than silently passing. CLEAN=1 forces a from-scratch build.
ALREADY_BUILT=0
[ -f "$MICRO_XRCE_BUILD_DIR/libmicroxrcedds_agent.so" ] && ALREADY_BUILT=1

mkdir -p "$MICRO_XRCE_BUILD_DIR"; cd "$MICRO_XRCE_BUILD_DIR"
log "src=$MICRO_XRCE_SRC"
log "build=$MICRO_XRCE_BUILD_DIR  toolchain=$CMAKE_TOOLCHAIN_FILE"
log "cmake=$SYSTEM_CMAKE ($cmake_ver)  type=$CMAKE_BUILD_TYPE  jobs=$JOBS"

# Drive configure + build with the system cmake (so every ExternalProject sub-build uses it and
# clears the >= 3.20 bar) under a system-only PATH; the toolchain file sources Poky for the cross
# compiler/sysroot via POKY_ENVIRONMENT_SETUP. unset LD_LIBRARY_PATH so host libs don't leak in.
run_cmake() { ( export PATH="/usr/local/bin:/usr/bin:$PATH"; unset LD_LIBRARY_PATH
  POKY_ENVIRONMENT_SETUP="$POKY_ENVIRONMENT_SETUP" "$SYSTEM_CMAKE" "$@" ); }

# MICRO_XRCE_BUILD_DIR is passed through to the toolchain: a product cross.cmake (e.g. WL's) derives
# its CMAKE_FIND_ROOT_PATH / CMAKE_PREFIX_PATH from <MICRO_XRCE_BUILD_DIR>/temp_install. Pointing it
# at THIS build dir (not the product's default/vendored one) keeps the SuperBuild self-contained.
#
# SINGLE-PASS, the dependency graph is correct in the fork: its SuperBuild.cmake passes -Dfastcdr_DIR
# to the Fast-DDS ExternalProject, so Fast-DDS reuses the SuperBuild's shared FastCDR instead of
# building its bundled thirdparty/fastcdr 2.3.5; Fast-DDS DEPENDS on fastcdr so FastCDR is installed
# before Fast-DDS configures. No prebuild / 2-pass / version-patch is needed. The closure guard below
# verifies the single-FastCDR invariant — if a build ever shows a bundled 2.3.x, the fork's
# fastcdr_DIR wiring regressed.
if [ "$ALREADY_BUILT" = 1 ]; then
  log "libmicroxrcedds_agent.so already built — skipping build, running closure validation only (pass CLEAN=1 to force rebuild)"
else
  log "configuring SuperBuild"
  run_cmake "$MICRO_XRCE_SRC" \
    -DCMAKE_TOOLCHAIN_FILE="$CMAKE_TOOLCHAIN_FILE" \
    -DMICRO_XRCE_BUILD_DIR="$MICRO_XRCE_BUILD_DIR" \
    -DCMAKE_BUILD_TYPE="$CMAKE_BUILD_TYPE" \
    $UAGENT_CMAKE_ARGS \
    || die "SuperBuild configure failed"
  log "building SuperBuild (FastCDR + FastDDS + microxrcedds_agent) — first build fetches sources, slow"
  run_cmake --build "$MICRO_XRCE_BUILD_DIR" -j "$JOBS" || die "SuperBuild build failed"
fi

# ── Fail-closed presence + FastCDR-closure assertions ─────────────────────────
[ -f "$MICRO_XRCE_BUILD_DIR/libmicroxrcedds_agent.so" ] || die "libmicroxrcedds_agent.so not produced"
fastcdr_lib="$(find "$MICRO_XRCE_TEMP_INSTALL_DIR" -name 'libfastcdr.so.*.*' 2>/dev/null | head -1)"
[ -n "$fastcdr_lib" ] || die "FastCDR lib (libfastcdr.so.*) not produced under $MICRO_XRCE_TEMP_INSTALL_DIR"
case " $UAGENT_CMAKE_ARGS " in
  *"-DUAGENT_FAST_PROFILE=OFF"*) fastdds_lib="" ;;
  *) fastdds_lib="$(find "$MICRO_XRCE_TEMP_INSTALL_DIR" -name 'libfastdds.so.*.*' 2>/dev/null | head -1)"
     [ -n "$fastdds_lib" ] || die "FastDDS lib (libfastdds.so.*) not produced (Fast profile on)" ;;
esac
# CLOSURE INVARIANT: exactly ONE real FastCDR version across the whole build, and NO 2.3.x
# (FastDDS's bundled). A 2.3.x present means FastDDS built its bundled FastCDR instead of reusing
# the shared 2.2.x — the runtime-symbol-clash bug.
if find "$MICRO_XRCE_BUILD_DIR" -name 'libfastcdr.so.2.3.*' 2>/dev/null | grep -q .; then
  die "FastCDR closure violation: FastDDS bundled libfastcdr.so.2.3.x is present — it did NOT reuse the shared FastCDR:
$(find "$MICRO_XRCE_BUILD_DIR" -name 'libfastcdr.so.2.3.*' | sed 's/^/    /')"
fi
fastcdr_versions="$(find "$MICRO_XRCE_BUILD_DIR" -name 'libfastcdr.so.[0-9]*.[0-9]*' 2>/dev/null | sed 's#.*/##' | sort -u)"
[ "$(echo "$fastcdr_versions" | grep -c .)" -eq 1 ] \
  || die "FastCDR closure violation: multiple FastCDR versions in the build:
$(echo "$fastcdr_versions" | sed 's/^/    /')"
# libfastdds must NEED the build's own FastCDR — not an EXTERNAL one (e.g. a product's stale
# vendored libfastcdr leaked in via the toolchain's CMAKE_PREFIX_PATH/find-root). This catches the
# vendored-coexistence leak that physical-file scanning alone misses (the leaked lib is outside
# this build dir).
if [ -n "$fastdds_lib" ]; then
  _re="$(command -v aarch64-poky-linux-readelf 2>/dev/null || command -v readelf)"
  fdds_fastcdr="$("$_re" -d "$fastdds_lib" 2>/dev/null | grep -oE 'libfastcdr\.so[^]]*' | sort -u)"
  [ "$fdds_fastcdr" = "${fastcdr_lib##*/}" ] \
    || die "FastCDR closure violation: libfastdds NEEDs '$fdds_fastcdr' but this build's FastCDR is '${fastcdr_lib##*/}'.
  FastDDS linked an EXTERNAL FastCDR (likely a product's stale vendored build leaking via the
  toolchain find-root). Build with that vendored tree absent (the Step-4 end state)."
fi
log "OK: $MICRO_XRCE_BUILD_DIR/libmicroxrcedds_agent.so"
log "FastCDR (single, shared): ${fastcdr_lib##*/}"
if [ -n "$fastdds_lib" ]; then log "FastDDS: ${fastdds_lib##*/}"; else log "FastDDS: (Fast profile disabled — skipped)"; fi
