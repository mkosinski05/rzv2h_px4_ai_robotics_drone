#!/usr/bin/env bash
# check-agent-rpath.sh — deploy-hygiene guard for the cross-built CustomXRCEAgent.
#
# Drone preset gate: linking product-external libs (DRP-AI,
# GStreamer) by absolute path is correct (the SONAME lands in DT_NEEDED), but CMake
# may also bake a build-tree RPATH/RUNPATH containing host paths. Those paths do
# not exist on the board (which uses LD_LIBRARY_PATH=/home/root/agent_libs) and
# leak the host layout. This guard fails the build if:
#   - RPATH/RUNPATH contains a host build path, the sysroot, or rzv_drp-ai_tvm
#   - any DT_NEEDED entry is an absolute path instead of a bare SONAME
#
# Usage:
#   tools/check-agent-rpath.sh <ELF> [readelf]
# Exit: 0 = clean (PASS), non-zero = leak (FAIL).
set -euo pipefail

BIN="${1:-}"
READELF="${2:-${READELF:-readelf}}"
die(){ echo "[check-agent-rpath] FAIL: $*" >&2; exit 1; }

[ -n "$BIN" ] || die "usage: $0 <ELF> [readelf]"
[ -f "$BIN" ] || die "ELF not found: $BIN"
command -v "$READELF" >/dev/null 2>&1 || die "readelf not found ('$READELF') — pass the cross readelf as arg 2 or set READELF"

DYN="$("$READELF" -d "$BIN" 2>/dev/null)"

# 1) No build-host / sysroot / TVM paths in RPATH or RUNPATH.
RPATHS="$(printf '%s\n' "$DYN" | grep -iE 'RPATH|RUNPATH' || true)"
if [ -n "$RPATHS" ]; then
  # Patterns that must never appear in a deployable binary's run path.
  if printf '%s\n' "$RPATHS" | grep -qiE '/home/|/opt/toolchains/|rzv_drp-ai_tvm|/sysroots/|Micro-XRCE-DDS-Agent/build'; then
    echo "[check-agent-rpath] offending RPATH/RUNPATH:" >&2
    printf '%s\n' "$RPATHS" >&2
    die "build-tree/host RPATH leaked into $BIN — set SKIP_BUILD_RPATH TRUE on the target"
  fi
fi

# 2) Every DT_NEEDED must be a bare SONAME, never an absolute path.
if printf '%s\n' "$DYN" | grep -i 'NEEDED' | grep -q '\['; then
  if printf '%s\n' "$DYN" | grep -i 'NEEDED' | grep -qE '\[/'; then
    printf '%s\n' "$DYN" | grep -i 'NEEDED' | grep -E '\[/' >&2
    die "DT_NEEDED contains an absolute path — link items must resolve to a SONAME"
  fi
fi

echo "[check-agent-rpath] PASS: no host/sysroot RPATH leak; all DT_NEEDED are bare SONAMEs"
