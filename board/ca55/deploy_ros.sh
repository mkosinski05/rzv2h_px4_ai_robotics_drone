#!/usr/bin/env bash
# deploy_ros.sh — deploy the (cross-built, aarch64) ROS 2 closure to the drone board's merge-install.
# The ROS deploy was ad-hoc tar/scp (and prepare_board.sh used rsync — absent on Yocto — and a
# stale target). This is the committed, hardened path (mirrors board/ca55/deploy_ca55.sh):
#   - SOURCE of truth: board/ca55/ros2_ws/install, produced by `tools/cross_build_ros.sh` (aarch64).
#   - HOST ELF ARCH GATE: refuse to ship a non-aarch64 install to the board (fail closed).
#   - Yocto-correct transfer (tar+scp, no rsync). Extract-over-merge in place (the board is disk-tight,
#     so no 2x .new swap); services stopped during the swap, restarted after.
#   - RETIRE removed packages: explicitly delete the retired msg pkgs from the board so `ros2 interface
#     list` doesn't lie and stale .so can't be loaded (stale state hides otherwise).
#   - POST-DEPLOY verify: new capability types resolve, retired packages are gone.
# Gated by ALLOW_BOARD_DEPLOY. NO reboot/arm/props.
#
#   tools/cross_build_ros.sh --product drone --product-root . --px4-prebuilt <dir>   # build aarch64 first
#   ALLOW_BOARD_DEPLOY=true RZV_TARGET_HOST=192.168.0.141 board/ca55/deploy_ros.sh
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"            # board/ca55
ROS_INSTALL="${RZV_ROS_INSTALL:-$SCRIPT_DIR/ros2_ws/install}"
B_ROS2="${RZV_TARGET_ROS_INSTALL:-/home/root/ros2_ws/install}"        # where the board's services source
HOST="${RZV_TARGET_HOST:-192.168.0.141}"
USER="${RZV_TARGET_USER:-root}"
SSH_OPTS="${RZV_SSH_OPTIONS:--o StrictHostKeyChecking=no -o ConnectTimeout=8}"
TGT="${USER}@${HOST}"
# Services that source the ROS install (stopped during swap, restarted after). Override via env.
ROS_SERVICES="${RZV_ROS_SERVICES:-ros2-gesture.service active-track.service px4-follower.service px4-follower-enable.service}"
# Packages retired by the #1 capability split — purged from the board so they can't linger/lie.
RETIRED_PKGS="${RZV_RETIRED_PKGS:-active_track_msgs gesture_msgs}"

log(){ echo "[deploy-ros] $*"; }
die(){ echo "[deploy-ros] ERROR: $*" >&2; exit 1; }

[ "${ALLOW_BOARD_DEPLOY:-}" = "true" ] || die "gated: re-run with ALLOW_BOARD_DEPLOY=true. NO reboot/arm/props."
[ -d "$ROS_INSTALL/lib" ] || die "ROS install not found/empty: $ROS_INSTALL — run tools/cross_build_ros.sh first (fail closed)"

# ── HOST ELF arch gate: never ship amd64 libs to the aarch64 board ──
SAMPLE="$(find "$ROS_INSTALL/lib" -name '*.so' ! -path '*px4_msgs*' -print -quit 2>/dev/null)"
[ -n "$SAMPLE" ] || die "no .so under $ROS_INSTALL/lib (fail closed)"
ARCH="$(file -b "$SAMPLE")"
case "$ARCH" in
  *aarch64*) log "arch gate OK: aarch64 (${SAMPLE##*/})";;
  *) die "ROS install is NOT aarch64 — refusing to deploy wrong-arch libs: ${SAMPLE##*/}: $ARCH";;
esac

TARBALL="$(mktemp --suffix=.tgz)"; trap 'rm -f "$TARBALL"' EXIT
tar -C "$ROS_INSTALL" -czf "$TARBALL" . || die "tar failed"
log "staged $(du -h "$TARBALL" | cut -f1) → $TGT:$B_ROS2"
scp $SSH_OPTS "$TARBALL" "$TGT:/tmp/ros_closure.tgz" || die "scp failed"

# shellcheck disable=SC2029
ssh $SSH_OPTS "$TGT" "set -e
  for s in ${ROS_SERVICES}; do systemctl stop \"\$s\" 2>/dev/null || true; done
  mkdir -p '${B_ROS2}'
  # retire removed packages first (lib/share/include) so stale .so/interfaces are gone
  for p in ${RETIRED_PKGS}; do
    rm -rf \"${B_ROS2}/share/\$p\" \"${B_ROS2}/include/\$p\" \"${B_ROS2}/lib/\$p\"
    rm -f  \"${B_ROS2}/lib/\"lib\${p}__*.so* \"${B_ROS2}/lib/python3\"*/site-packages/\$p 2>/dev/null || true
    find \"${B_ROS2}/lib/python3\"*/site-packages -maxdepth 1 -name \"\$p\" -exec rm -rf {} + 2>/dev/null || true
  done
  tar -xzf /tmp/ros_closure.tgz -C '${B_ROS2}'    # extract-over merge (disk-tight: no 2x swap)
  rm -f /tmp/ros_closure.tgz
  for s in ${ROS_SERVICES}; do systemctl start \"\$s\" 2>/dev/null || true; done
  sleep 5
  source /opt/ros/jazzy/setup.bash 2>/dev/null || true
  source '${B_ROS2}/setup.bash' 2>/dev/null || true
  echo '--- post-deploy verify ---'
  for t in rzv2h_perception_2d_msgs/msg/Track2D rzv2h_hri_msgs/msg/GestureObservation; do
    timeout 6 ros2 interface show \"\$t\" >/dev/null 2>&1 && echo \"  OK new type: \$t\" || { echo \"  FAIL: new type missing: \$t\"; exit 1; }
  done
  for p in ${RETIRED_PKGS}; do
    if ls \"${B_ROS2}/lib/\"lib\${p}__*.so* >/dev/null 2>&1 || [ -d \"${B_ROS2}/share/\$p\" ]; then echo \"  FAIL: retired pkg still present: \$p\"; exit 1; fi
    echo \"  OK retired: \$p\"
  done" \
  || die "board apply failed (services/types/retire-check). The board may need manual recovery; check 'journalctl -u ros2-gesture'."
log "deploy OK → $TGT:$B_ROS2 (aarch64, new capability types present, retired pkgs purged)"
