#!/usr/bin/env bash
# cross_build_ros.sh — REPRODUCIBLE aarch64 cross-build of a product's ROS closure for the RZ/V2H board.
#
# `tools/build.sh --component ros` runs a PLAIN host `colcon build` (native amd64) — fine
# for CI/dry-runs and the duplicate-base guard, but it must NOT be deployed to the aarch64 board. This is
# the authoritative board build: it runs the Renesas xbuild Docker image (cross-colcon-build + the
# aarch64 sysroot from ~/toolchains/env.conf), resolves the product's app base paths from
# products/<p>.yaml, stages a prebuilt aarch64 px4_msgs (so it isn't rebuilt from source), and writes a
# deterministic merge-install to <product-root>/board/ca55/ros2_ws/install. It then ARCH-GATES the output
# (refuses to leave amd64 .so where the deploy path will pick them up).
#
# Usage:
#   tools/cross_build_ros.sh --product {drone|wl} --product-root DIR \
#       [--px4-prebuilt DIR] [--image IMG] [--packages-up-to PKG]
#   # --px4-prebuilt: a dir containing an aarch64 px4_msgs install (lib/include/share). Stage it from a
#   #   board:  ssh root@<board> 'cd /home/root/ros2_ws/install && tar czf - px4_msgs' | tar xzf - -C DIR
set -euo pipefail

IMAGE="${RZV_XBUILD_IMAGE:-ghcr.io/renesas-rdk/rzv2h_ubuntu_xbuild:latest}"
PRODUCT="" PRODUCT_ROOT="" PX4_PREBUILT="" UP_TO=""
while [ $# -gt 0 ]; do
  case "$1" in
    --product)        PRODUCT="${2:-}"; shift 2;;
    --product-root)   PRODUCT_ROOT="$(realpath "${2:-}")"; shift 2;;
    --px4-prebuilt)   PX4_PREBUILT="$(realpath "${2:-}")"; shift 2;;
    --image)          IMAGE="${2:-}"; shift 2;;
    --packages-up-to) UP_TO="${2:-}"; shift 2;;
    *) echo "unknown arg: $1" >&2; exit 2;;
  esac
done
[ -n "$PRODUCT" ] && [ -n "$PRODUCT_ROOT" ] || { echo "usage: $0 --product {drone|wl} --product-root DIR [--px4-prebuilt DIR]" >&2; exit 2; }

SELF="$(realpath "${BASH_SOURCE[0]}")"
PLATFORM_ROOT="$(dirname "$(dirname "$SELF")")"
YAML="$PLATFORM_ROOT/products/${PRODUCT}.yaml"
[ -f "$YAML" ] || { echo "no product yaml: $YAML" >&2; exit 1; }
[ -n "$UP_TO" ] || UP_TO="rzv2h_bringup_${PRODUCT}"
OUT="$PRODUCT_ROOT/board/ca55/ros2_ws"

# Resolve ros_base_paths (+ external_ros package paths e.g. px4_msgs) from the YAML — same source of
# truth as tools/build.sh. Emit container-side paths: platform → /plat, product → /prod.
mapfile -t CONTAINER_BASES < <(python3 - "$YAML" "$PLATFORM_ROOT" "$PRODUCT_ROOT" <<'PY'
import sys, yaml, os
ypath, plat, prod = sys.argv[1], sys.argv[2], sys.argv[3]
doc = yaml.safe_load(open(ypath, encoding="utf-8")) or {}
def to_container(p):
    p = p.replace("${PLATFORM_ROOT}", plat).replace("${PRODUCT_ROOT}", prod)
    if not os.path.isabs(p):
        p = os.path.join(plat, p)
    if p.startswith(plat):  return "/plat" + p[len(plat):]
    if p.startswith(prod):  return "/prod" + p[len(prod):]
    return p
for b in (doc.get("ros_base_paths") or []):
    print(to_container(b))
for pkg in ((doc.get("external_ros") or {}).get("packages") or []):
    if pkg.get("path"): print(to_container(pkg["path"]))
PY
)
[ "${#CONTAINER_BASES[@]}" -gt 0 ] || { echo "no ros_base_paths resolved from $YAML" >&2; exit 1; }

echo "[cross-build] product=$PRODUCT  up-to=$UP_TO  out=$OUT/install"
echo "[cross-build] base-paths (container): ${CONTAINER_BASES[*]}"
rm -rf "$OUT/build" "$OUT/log"; mkdir -p "$OUT/install"

DOCKER_ARGS=(--rm --privileged
  -v "$PLATFORM_ROOT:/plat:ro"
  -v "$PRODUCT_ROOT:/prod:ro"
  -v "$OUT:/ws")
PX4_SKIP=""
if [ -n "$PX4_PREBUILT" ]; then
  [ -d "$PX4_PREBUILT/px4_msgs" ] || { echo "--px4-prebuilt must contain px4_msgs/ (aarch64 install)" >&2; exit 1; }
  DOCKER_ARGS+=(-v "$PX4_PREBUILT:/px4:ro")
  PX4_SKIP="--packages-skip px4_msgs"
fi

docker run "${DOCKER_ARGS[@]}" "$IMAGE" bash -c "
  set -e
  if [ -n '$PX4_SKIP' ]; then
    cp -r /px4/px4_msgs/. /ws/install/
    for s in \$(find /ws/install/share/px4_msgs -name 'package.sh' -o -name 'package.bash' -o -name 'package.dsv' 2>/dev/null); do
      sed -i 's|/home/root/ros2_ws/install/px4_msgs|/ws/install|g; s|/home/root/ros2_ws/install|/ws/install|g' \"\$s\" 2>/dev/null || true
    done
  fi
  source /home/ubuntu/toolchains/env.conf 2>/dev/null || true
  export AMENT_PREFIX_PATH=/ws/install:\${AMENT_PREFIX_PATH:-}
  cd /ws
  cross-colcon-build --packages-up-to '$UP_TO' $PX4_SKIP \
    --base-paths ${CONTAINER_BASES[*]} \
    --install-base /ws/install --merge-install
"

# ── ELF arch gate: the board is aarch64; refuse to leave amd64 libs in the deploy tree ──
echo "[cross-build] ARCH GATE: verifying output .so are aarch64"
SAMPLE="$(find "$OUT/install/lib" -name '*.so' ! -path '*px4_msgs*' -print -quit 2>/dev/null)"
[ -n "$SAMPLE" ] || { echo "[cross-build] FATAL: no .so produced under $OUT/install/lib" >&2; exit 1; }
ARCH="$(file -b "$SAMPLE")"
case "$ARCH" in
  *aarch64*|*ARM\ aarch64*) echo "[cross-build] OK: aarch64 ($SAMPLE)";;
  *) echo "[cross-build] FATAL: output is NOT aarch64 — refusing (would deploy wrong-arch libs to board):" >&2
     echo "    $SAMPLE: $ARCH" >&2; exit 1;;
esac
echo "[cross-build] done → $OUT/install (aarch64, merge-install)"
