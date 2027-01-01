#!/bin/bash
# bootstrap.sh — single entry point to set up / verify a RZ/V2H dev+verify environment.
#
# Project-independent (lives in the platform). Run once on a new machine:
#
#   ./bootstrap.sh                 # check the host dev/verify environment + print quickstart
#   ./bootstrap.sh check           # same as default (verify host prerequisites only)
#   ./bootstrap.sh board <IP>      # set up a board for verify, incl. CR8 dynamic reload
#
# It verifies the toolchains/SDKs the platform tools assume and confirms the CR8 dynamic-reload
# bundle (ca55/cr8_rproc_debug) is ready. It does NOT download proprietary Renesas toolchains —
# for anything MISSING it prints what to install. Paths are overridable via env vars.
set -uo pipefail

HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"

# --- overridable locations (defaults match the reference dev host) ---
POKY_ROOT="${POKY_ROOT:-/opt/toolchains/poky/3.1.31}"
POKY_AARCH64="${POKY_AARCH64:-$POKY_ROOT/sysroots/x86_64-pokysdk-linux/usr/bin/aarch64-poky-linux/aarch64-poky-linux-gcc}"
DTC="${DTC:-$POKY_ROOT/sysroots/x86_64-pokysdk-linux/usr/bin/dtc}"
ARM_NONE_EABI="${ARM_NONE_EABI:-$(ls /opt/toolchains/gcc_arm/*/*/bin/arm-none-eabi-gcc 2>/dev/null | head -1)}"
XBUILD_IMAGE="${XBUILD_IMAGE:-ghcr.io/renesas-rdk/rzv2h_ubuntu_xbuild:latest}"
KDIR="${KDIR:-$HOME/workspace/04_GIT/yocto_kernel_headers/build}"   # board kernel-devel (only for .ko rebuild)
CR8_DBG="$HERE/ca55/cr8_rproc_debug"

PASS=0; MISS=0
ok()   { printf '  \033[32mOK\033[0m   %s\n' "$1"; PASS=$((PASS+1)); }
miss() { printf '  \033[31mMISS\033[0m %s\n     -> %s\n' "$1" "$2"; MISS=$((MISS+1)); }

check_env() {
  echo "== RZ/V2H dev/verify environment check =="

  echo "[ROS2 cross-build]"
  if command -v docker >/dev/null && docker images 2>/dev/null | grep -q rzv2h_ubuntu_xbuild; then
    ok "docker xbuild image present"
  else
    miss "docker xbuild image '$XBUILD_IMAGE'" "docker pull $XBUILD_IMAGE (and register qemu-aarch64 binfmt)"
  fi
  command -v vcs >/dev/null && ok "vcs (vcstool)" || miss "vcs (vcstool)" "pip install vcstool"

  echo "[cross toolchains]"
  [ -x "$POKY_AARCH64" ] && ok "poky aarch64 gcc ($($POKY_AARCH64 -dumpversion 2>/dev/null))" \
    || miss "poky aarch64 gcc" "install Poky SDK at $POKY_ROOT (or set POKY_ROOT)"
  [ -n "$ARM_NONE_EABI" ] && [ -x "$ARM_NONE_EABI" ] && ok "arm-none-eabi gcc (CR8 firmware + ELF pack)" \
    || miss "arm-none-eabi gcc" "install arm-gnu-toolchain (or set ARM_NONE_EABI)"
  [ -x "$DTC" ] || command -v dtc >/dev/null && ok "dtc (device-tree compiler)" \
    || miss "dtc" "install device-tree-compiler (or set DTC)"

  echo "[CR8 dynamic reload]"
  if [ -f "$CR8_DBG/rz_cr8_rproc.ko" ]; then
    KOVM="$(strings "$CR8_DBG/rz_cr8_rproc.ko" | sed -n 's/^vermagic=//p' | awk '{print $1}')"
    ok "prebuilt rz_cr8_rproc.ko (vermagic $KOVM)"
  else
    miss "rz_cr8_rproc.ko" "build it: KDIR=<kernel-devel> $CR8_DBG/build.sh"
  fi
  [ -d "$KDIR" ] && ok "board kernel-devel tree (KDIR=$KDIR) — for .ko rebuild on kernel bump" \
    || echo "  note: KDIR not found ($KDIR) — only needed to REBUILD the .ko after a kernel bump"

  echo
  printf 'Summary: %d OK, %d missing.\n' "$PASS" "$MISS"
  cat <<EOF

Quickstart:
  1. Import repos:   vcs import src < $HERE/manifests/<project>.repos
  2. Build CA55:     see $HERE/README.md (colcon / tools/cross_build_ros.sh)
  3. Per board:      ./bootstrap.sh board <BOARD_IP>     # incl. CR8 dynamic reload
  4. CR8 iterate:    $CR8_DBG/reload.sh <BOARD_IP>       # reload CR8 fw, no CA55 reboot
EOF
  [ "$MISS" -eq 0 ] || echo "(resolve MISSING items above before building.)"
}

setup_board() {
  local ip="${1:?usage: ./bootstrap.sh board <IP>}"
  echo "== board setup: $ip =="
  echo "[CR8 dynamic reload]"
  "$CR8_DBG/install.sh" "$ip"
  echo
  echo "Done. Iterate CR8 firmware with: $CR8_DBG/reload.sh $ip"
}

case "${1:-check}" in
  check|"") check_env ;;
  board)    shift; setup_board "$@" ;;
  *) echo "usage: ./bootstrap.sh [check | board <IP>]"; exit 2 ;;
esac
