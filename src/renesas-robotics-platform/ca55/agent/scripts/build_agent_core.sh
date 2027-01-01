#!/usr/bin/env bash
# build_agent_core.sh — shared, product-neutral CustomXRCEAgent build core (Phase 7a).
#
# Invoked by tools/build.sh --component agent with config resolved from products/<product>.yaml
# `agent:` block. It owns the BUILD-side guards that were previously duplicated in each product's
# build_platform_agent.sh:
#   - platform pin/clean guard (product pins platform via the src/renesas-robotics-platform submodule gitlink)
#   - rsc_table ABI drift guard across the product's rsc_table headers + platform canonical
#   - XRCE SuperBuild (shared helper) from the canonical fork
#   - cmake configure + build of CustomXRCEAgent (-DRZV2H_PRODUCT + product cmake_args)
#   - quarantined-source build-guard (no re-introduced in-repo agent sources compiled)
#   - SONAME + FastCDR-closure guard on the final binary (the FastDDS-version-split catch)
#
# It does NOT deploy: board deploy (systemd drop-in, /home/root/agent_libs swap, /proc/maps check,
# service restart) is board/network-specific, hard-gated, and stays in the product repo wrapper.
#
# Config (env, set by tools/build.sh):
#   RZV2H_PRODUCT            drone|wl
#   PRODUCT_ROOT            consuming product repo root (holds the src/renesas-robotics-platform submodule)
#   RZV2H_PLATFORM_DIR      platform checkout doing the build (PLATFORM_ROOT)
#   POKY_ENV               Poky environment-setup script
#   AGENT_CROSS            CMake cross toolchain file (product-local)
#   AGENT_BUILD_DIR        agent build dir (product-local)
#   AGENT_MICRO_XRCE_BUILD_DIR  XRCE SuperBuild output dir (product-local)
#   AGENT_CMAKE_ARGS       newline-separated KEY=VAL (e.g. RZV_DRP_TVM_DIR=...); each → -DKEY=VAL
#   AGENT_RSCTBL_HEADERS   newline-separated product rsc_table.h paths for the ABI guard
#   AGENT_FORBIDDEN_REGEX  ERE matched against compile_commands.json "file": entries (quarantine)
#   PIN_MODE               staged|committed (how to read the product's platform pin gitlink)
#   ALLOW_DIRTY=1          allow a dirty platform tree (local dev)
#   ALLOW_PIN_MISMATCH=1   allow platform HEAD != product pin (platform-dev / platform-ahead builds)
#   CLEAN_XRCE_SUPERBUILD=1  force a clean SuperBuild
set -euo pipefail

log(){ echo "[agent-core] $*"; }
die(){ echo "[agent-core] ERROR: $*" >&2; exit 1; }

: "${RZV2H_PRODUCT:?RZV2H_PRODUCT required}"
: "${PRODUCT_ROOT:?PRODUCT_ROOT required}"
: "${RZV2H_PLATFORM_DIR:?RZV2H_PLATFORM_DIR required}"
: "${POKY_ENV:?POKY_ENV required}"   # path string from products/<p>.yaml toolchain: (may be absent in Docker mode)
: "${AGENT_CROSS:?AGENT_CROSS (cmake_toolchain_file) required}"
: "${AGENT_BUILD_DIR:?AGENT_BUILD_DIR (build_dir) required}"
: "${AGENT_MICRO_XRCE_BUILD_DIR:?AGENT_MICRO_XRCE_BUILD_DIR (micro_xrce_build_dir) required}"
PIN_MODE="${PIN_MODE:-staged}"
ALLOW_DIRTY="${ALLOW_DIRTY:-0}"
ALLOW_PIN_MISMATCH="${ALLOW_PIN_MISMATCH:-0}"
MICRO_XRCE_BUILD_DIR="$AGENT_MICRO_XRCE_BUILD_DIR"
BUILD_DIR="$AGENT_BUILD_DIR"
CROSS="$AGENT_CROSS"

[ -d "$RZV2H_PLATFORM_DIR/ca55/agent" ] || die "RZV2H_PLATFORM_DIR has no ca55/agent: $RZV2H_PLATFORM_DIR"
[ -f "$CROSS" ]    || die "cross toolchain file not found: $CROSS"

# Toolchain mode (explicit, fail-closed): RZV2H_AGENT_TOOLCHAIN_MODE = auto (default) | poky | docker.
#   - Docker mode is entered ONLY when explicitly requested (mode=docker, set by the Docker wrapper)
#     OR when POKY_ENV is empty (no SDK declared). It then REQUIRES CC/CXX/SDKTARGETSYSROOT.
#   - Otherwise Poky is mandatory: a non-empty POKY_ENV that does not resolve to a file is a broken
#     SDK config and fails LOUDLY — it must NOT silently fall back to a Docker toolchain just because
#     CC/CXX happen to be exported in the shell.
# cross.cmake + build_micro_xrce_superbuild.sh consume POKY_ENV: empty => cross vars already exported.
TOOLCHAIN_MODE="${RZV2H_AGENT_TOOLCHAIN_MODE:-auto}"
case "$TOOLCHAIN_MODE" in auto|poky|docker) ;; *) die "RZV2H_AGENT_TOOLCHAIN_MODE must be auto|poky|docker (got '$TOOLCHAIN_MODE')";; esac
if [ "$TOOLCHAIN_MODE" = "docker" ] || { [ "$TOOLCHAIN_MODE" = "auto" ] && [ -z "$POKY_ENV" ]; }; then
  [ -n "${CC:-}" ] && [ -n "${CXX:-}" ] && [ -n "${SDKTARGETSYSROOT:-}" ] \
    || die "toolchain mode=docker but CC/CXX/SDKTARGETSYSROOT not all set"
  log "toolchain: Docker/custom (mode=$TOOLCHAIN_MODE) CC=$CC SDKTARGETSYSROOT=$SDKTARGETSYSROOT"
  POKY_ENV=""   # signal Docker mode to cross.cmake + the SuperBuild helper (do not source Poky)
else
  # Poky required (mode=poky, or auto with a declared POKY_ENV).
  [ -f "$POKY_ENV" ] || die "Poky env not found: $POKY_ENV — fix the SDK path, or set RZV2H_AGENT_TOOLCHAIN_MODE=docker with CC/CXX/SDKTARGETSYSROOT for a Docker build"
  log "toolchain: Poky SDK env $POKY_ENV"
fi

_resolve_lib_dirs() {
  local fdds fcdr
  fdds="$(find "$MICRO_XRCE_BUILD_DIR/temp_install" -name 'libfastdds.so' 2>/dev/null | head -1)"
  fcdr="$(find "$MICRO_XRCE_BUILD_DIR/temp_install" -name 'libfastcdr.so' 2>/dev/null | head -1)"
  [ -f "$fdds" ] || die "FastDDS (libfastdds.so) not under $MICRO_XRCE_BUILD_DIR/temp_install — SuperBuild incomplete"
  [ -f "$fcdr" ] || die "FastCDR (libfastcdr.so) not under $MICRO_XRCE_BUILD_DIR/temp_install — SuperBuild incomplete"
  FDDS_LIB="$(dirname "$fdds")"
  FCDR_LIB="$(dirname "$fcdr")"
}

# 1) Platform pin/clean guard — the product pins the platform via its src/renesas-robotics-platform gitlink.
case "$PIN_MODE" in
  staged)    PIN_SHA="$(git -C "$PRODUCT_ROOT" rev-parse :src/renesas-robotics-platform 2>/dev/null || true)";;
  committed) PIN_SHA="$(git -C "$PRODUCT_ROOT" rev-parse HEAD:src/renesas-robotics-platform 2>/dev/null || true)";;
  *) die "PIN_MODE must be staged|committed (got '$PIN_MODE')";;
esac
HEAD_SHA="$(git -C "$RZV2H_PLATFORM_DIR" rev-parse HEAD 2>/dev/null || true)"
if [[ "$PIN_SHA" =~ ^[0-9a-f]{40}$ ]]; then
  if [ "$HEAD_SHA" = "$PIN_SHA" ]; then
    log "platform HEAD matches product pin: $PIN_SHA"
  elif [ "$ALLOW_PIN_MISMATCH" = "1" ]; then
    log "WARN: platform HEAD ($HEAD_SHA) != product pin ($PIN_SHA) — ALLOW_PIN_MISMATCH=1 (platform-dev build)"
  else
    die "platform HEAD ($HEAD_SHA) != product pin ($PIN_SHA) — 'git submodule update --init src/renesas-robotics-platform' or re-pin; ALLOW_PIN_MISMATCH=1 for platform-dev"
  fi
else
  [ "$ALLOW_PIN_MISMATCH" = "1" ] \
    || die "no platform pin gitlink in $PRODUCT_ROOT (mode=$PIN_MODE) — pin the submodule, or ALLOW_PIN_MISMATCH=1 for dev"
  log "WARN: no product pin gitlink (ALLOW_PIN_MISMATCH=1, dev build)"
fi
if [ "$ALLOW_DIRTY" != "1" ]; then
  [ -z "$(git -C "$RZV2H_PLATFORM_DIR" status --porcelain --untracked-files=all 2>/dev/null)" ] \
    || die "platform checkout is dirty — release builds require a clean tree; set ALLOW_DIRTY=1 for local dev"
fi

# 2) rsc_table ABI drift guard (product CR8/agent headers vs platform canonical).
ABI_CHK="$RZV2H_PLATFORM_DIR/tools/check-rsctbl-abi.py"
[ -f "$ABI_CHK" ] || die "rsc_table ABI checker missing: $ABI_CHK"
if [ -n "${AGENT_RSCTBL_HEADERS:-}" ]; then
  mapfile -t _rsctbl <<< "$AGENT_RSCTBL_HEADERS"
  python3 "$ABI_CHK" "${_rsctbl[@]}" || die "rsc_table ABI drift across product headers + platform canonical"
  log "rsc_table ABI drift check: PASS (${#_rsctbl[@]} product headers)"
fi

# 3) XRCE SuperBuild from the canonical fork via the shared platform helper.
XRCE_SB="$RZV2H_PLATFORM_DIR/ca55/agent/scripts/build_micro_xrce_superbuild.sh"
MICRO_XRCE_SRC="$RZV2H_PLATFORM_DIR/third_party/Micro-XRCE-DDS-Agent"
[ -f "$XRCE_SB" ] || die "XRCE SuperBuild helper missing: $XRCE_SB"
[ -f "$MICRO_XRCE_SRC/CMakeLists.txt" ] \
  || die "canonical XRCE source missing at $MICRO_XRCE_SRC — init the nested submodule"
log "building XRCE SuperBuild → $MICRO_XRCE_BUILD_DIR"
MICRO_XRCE_SRC="$MICRO_XRCE_SRC" \
MICRO_XRCE_BUILD_DIR="$MICRO_XRCE_BUILD_DIR" \
CMAKE_TOOLCHAIN_FILE="$CROSS" \
POKY_ENVIRONMENT_SETUP="$POKY_ENV" \
CLEAN="${CLEAN_XRCE_SUPERBUILD:-0}" \
  bash "$XRCE_SB" || die "XRCE SuperBuild (platform helper) failed"

_resolve_lib_dirs
log "FastDDS: $FDDS_LIB ; FastCDR: $FCDR_LIB"

# 4) Configure + build CustomXRCEAgent (-DRZV2H_PRODUCT + product cmake_args).
EXTRA_D=()
if [ -n "${AGENT_CMAKE_ARGS:-}" ]; then
  while IFS= read -r kv; do
    [ -n "$kv" ] || continue
    EXTRA_D+=("-D${kv}")
  done <<< "$AGENT_CMAKE_ARGS"
fi
rm -rf "$BUILD_DIR"; mkdir -p "$BUILD_DIR"
unset LD_LIBRARY_PATH
if [ -n "$POKY_ENV" ]; then
  # shellcheck disable=SC1090
  source "$POKY_ENV" >/dev/null 2>&1 || die "failed to source Poky env: $POKY_ENV"
fi  # else Docker/custom mode: CC/CXX/SDKTARGETSYSROOT already in env; cross.cmake reads them directly
cmake -S "$RZV2H_PLATFORM_DIR/ca55/agent" -B "$BUILD_DIR" \
  -DCMAKE_TOOLCHAIN_FILE="$CROSS" \
  -DPOKY_ENVIRONMENT_SETUP="$POKY_ENV" \
  -DMICRO_XRCE_BUILD_DIR="$MICRO_XRCE_BUILD_DIR" \
  -DMICRO_XRCE_SRC_DIR="$MICRO_XRCE_SRC" \
  -DMICRO_XRCE_REQUIRE_BUILT=ON \
  -DRZV2H_PRODUCT="$RZV2H_PRODUCT" \
  "${EXTRA_D[@]}" \
  -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DCMAKE_EXE_LINKER_FLAGS="-Wl,-rpath-link,$FDDS_LIB -Wl,-rpath-link,$FCDR_LIB"
cmake --build "$BUILD_DIR" --target CustomXRCEAgent -j"$(nproc)"

# 4b) Product-flag-leak guard: core/ must not reference WL_*/DRONE_*/ENABLE_AI_CAMERA (CI-authoritative
# target defined in ca55/agent/CMakeLists.txt). Belongs in the shared core so wrappers stay thin.
cmake --build "$BUILD_DIR" --target check_product_flag_leak \
  || die "product-flag-leak guard failed (core/ leaks a product macro)"

# 5) Quarantine guard: no re-introduced in-repo agent sources were compiled.
if [ -n "${AGENT_FORBIDDEN_REGEX:-}" ] && [ -f "$BUILD_DIR/compile_commands.json" ]; then
  if grep -Eq "\"file\": *\"[^\"]*${AGENT_FORBIDDEN_REGEX}" "$BUILD_DIR/compile_commands.json"; then
    die "build compiled quarantined in-repo agent sources (regex: $AGENT_FORBIDDEN_REGEX) — must consume platform core only"
  fi
  log "quarantine build-guard OK: no in-repo agent sources compiled"
fi

BIN="$BUILD_DIR/CustomXRCEAgent"
[ -f "$BIN" ] || die "CustomXRCEAgent not produced"

READELF="$(command -v aarch64-poky-linux-readelf 2>/dev/null || command -v readelf)"
[ -n "$READELF" ] || die "no readelf available for the RPATH/SONAME guards"

# 6) RPATH hygiene — no build-tree RPATH/RUNPATH leaked into the deploy binary.
"$RZV2H_PLATFORM_DIR/tools/check-agent-rpath.sh" "$BIN" "$READELF" || die "agent RPATH guard failed"

# 7) SONAME/NEEDED guard — final binary's FastDDS/FastCDR NEEDED == agent lib's == what SuperBuild built.
_needed_dds() { "$READELF" -d "$1" 2>/dev/null | grep -oE 'lib(fastdds|fastcdr)\.so[^]]*' | sort -u; }
AGENT_LIB="$MICRO_XRCE_BUILD_DIR/libmicroxrcedds_agent.so"
bin_dds="$(_needed_dds "$BIN")"
lib_dds="$(_needed_dds "$AGENT_LIB")"
[ -n "$bin_dds" ] || die "SONAME guard: final binary has no FastDDS/FastCDR NEEDED — link is wrong"
if [ "$bin_dds" != "$lib_dds" ]; then
  die "SONAME guard: FastDDS/FastCDR NEEDED differ between core binary and agent lib (the version split).
  binary: $(echo "$bin_dds" | tr '\n' ' ')
  agent : $(echo "$lib_dds" | tr '\n' ' ')
  → check cross.cmake MICRO_XRCE_BUILD_DIR shadowing / find-root leak."
fi
built_fastdds="$(find "$MICRO_XRCE_BUILD_DIR/temp_install" -name 'libfastdds.so.*.*' 2>/dev/null | head -1 | sed 's#.*/##')"
built_fastcdr="$(find "$MICRO_XRCE_BUILD_DIR/temp_install" -name 'libfastcdr.so.*.*' 2>/dev/null | head -1 | sed 's#.*/##')"
while read -r soname; do
  case "$soname" in
    libfastdds.so*) [ "$soname" = "$built_fastdds" ] || die "SONAME guard: core NEEDs $soname but SuperBuild built $built_fastdds" ;;
    libfastcdr.so*) [ "$soname" = "$built_fastcdr" ] || die "SONAME guard: core NEEDs $soname but SuperBuild built $built_fastcdr" ;;
  esac
done <<< "$bin_dds"

# 6b) FastCDR CLOSURE guard — exactly ONE FastCDR across the closure, no 2.3.x anywhere.
LIBFASTDDS="$(find "$MICRO_XRCE_BUILD_DIR/temp_install" -name 'libfastdds.so.*.*' 2>/dev/null | head -1)"
if [ -n "$LIBFASTDDS" ]; then
  fdds_fastcdr="$("$READELF" -d "$LIBFASTDDS" 2>/dev/null | grep -oE 'libfastcdr\.so[^]]*' | sort -u)"
  agent_fastcdr="$(echo "$lib_dds" | grep '^libfastcdr')"
  [ "$fdds_fastcdr" = "$agent_fastcdr" ] || die "FastCDR closure: libfastdds NEEDs '$fdds_fastcdr' but agent lib NEEDs '$agent_fastcdr' — FastDDS built its bundled FastCDR instead of reusing the shared one."
fi
if find "$MICRO_XRCE_BUILD_DIR" -name 'libfastcdr.so.2.3.*' 2>/dev/null | grep -q .; then
  die "FastCDR closure: bundled libfastcdr.so.2.3.x present — FastDDS did not reuse the shared FastCDR:
$(find "$MICRO_XRCE_BUILD_DIR" -name 'libfastcdr.so.2.3.*' | sed 's/^/    /')"
fi
ti_fastcdr_vers="$(find "$MICRO_XRCE_BUILD_DIR/temp_install" -name 'libfastcdr.so.[0-9]*.[0-9]*' 2>/dev/null | sed 's#.*/##' | sort -u)"
[ "$(echo "$ti_fastcdr_vers" | grep -c .)" -eq 1 ] || die "FastCDR closure: multiple FastCDR versions in temp_install:
$(echo "$ti_fastcdr_vers" | sed 's/^/    /')"
log "SONAME+closure guard OK: single FastCDR ($built_fastcdr) across binary/agent-lib/libfastdds; FastDDS=$built_fastdds; no 2.3.x"

log "OK: $BIN ($(stat -c%s "$BIN") bytes) — platform-core $RZV2H_PRODUCT agent"
