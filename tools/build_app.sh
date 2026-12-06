#!/usr/bin/env bash
# build_app.sh — thin drone product wrapper over the platform build entrypoint (Phase 7c cutover).
# The CA55 app/agent/model build logic lives in the platform (src/renesas-robotics-platform/tools/build.sh +
# ca55/agent/scripts/build_agent_core.sh). This wrapper only supplies PRODUCT_ROOT + the Poky env
# (board/ca55/agent/cross.cmake is referenced via products/drone.yaml) and keeps board deploy product-side.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PRODUCT_ROOT="$(cd "$HERE/.." && pwd)"
PLATFORM="$PRODUCT_ROOT/src/renesas-robotics-platform"
[ -x "$PLATFORM/tools/build.sh" ] || { echo "platform submodule missing: $PLATFORM (git submodule update --init --recursive)"; exit 1; }

CMD="${1:-all}"
case "$CMD" in
  ros|agent|model|all)
    # NOTE: `ros`/`all` here run the platform build.sh ros component = PLAIN host colcon → NATIVE (amd64).
    # That is for CI / dry-runs / the duplicate-base guard ONLY — it must NOT be deployed to the board.
    # For a deployable aarch64 board build use `ros-board` (below).
    #
    # The native output goes to its OWN tree (board/ca55/ros2_ws_native), SEPARATE from the aarch64
    # board tree (board/ca55/ros2_ws) that `ros-board` writes and `deploy-ros` ships. Sharing one dir
    # made the two builds clobber each other's colcon CMakeCache (host paths vs the container's
    # /ws,/plat) → "CMakeCache directory is different" failures, and risked deploy-ros picking up
    # amd64 objects. Keeping them apart means `deploy-ros` always ships the arch-gated aarch64 tree.
    args=(--product drone --component "$CMD" --product-root "$PRODUCT_ROOT")
    case "$CMD" in ros|all) args+=(--ros-out "$PRODUCT_ROOT/board/ca55/ros2_ws_native");; esac
    "$PLATFORM/tools/build.sh" "${args[@]}"
    # U2: stamp the agent closure at BUILD time (wrapper stage contract + binary_src);
    # every later deploy verifies it (exact fresh-stage set) BEFORE any board mutation.
    case "$CMD" in agent|all)
      "$PLATFORM/tools/deploy_board.sh" drone stage-closure --product-root "$PRODUCT_ROOT" ;;
    esac
    ;;
  ros-board)
    # Reproducible aarch64 cross-build for the board (Renesas xbuild + arch gate). px4_msgs is staged
    # from a prebuilt aarch64 install dir, NOT built from source: the xbuild image's FastCDR is CDR-
    # incompatible with the board's runtime FastCDR for px4_msgs specifically (undefined symbol
    # eprosima::fastcdr::Cdr::serialize / BadParamException at runtime). We ship a board-compatible
    # px4_msgs at external/px4_msgs_prebuilt/px4_msgs and default --px4-prebuilt to it; override with
    # RZV_PX4_PREBUILT=<dir containing px4_msgs/>. See external/px4_msgs_prebuilt/README.md.
    args=(--product drone --product-root "$PRODUCT_ROOT")
    # Resolve a board-compatible px4_msgs prebuilt. RZV_PX4_PREBUILT (a dir containing px4_msgs/)
    # wins; otherwise extract the committed tarball to a gitignored cache and use that. The tarball
    # is ~6 MB (binaries + generated headers) so it is NOT committed unpacked.
    PX4_PREBUILT_DIR="${RZV_PX4_PREBUILT:-}"
    if [ -z "$PX4_PREBUILT_DIR" ]; then
      PB_TARBALL="$PRODUCT_ROOT/external/px4_msgs_prebuilt/px4_msgs_aarch64.tar.gz"
      if [ -f "$PB_TARBALL" ]; then
        PX4_PREBUILT_DIR="$PRODUCT_ROOT/board/ca55/.px4_msgs_prebuilt"
        if [ ! -d "$PX4_PREBUILT_DIR/px4_msgs" ] || [ "$PB_TARBALL" -nt "$PX4_PREBUILT_DIR/px4_msgs" ]; then
          rm -rf "$PX4_PREBUILT_DIR"; mkdir -p "$PX4_PREBUILT_DIR"
          tar xzf "$PB_TARBALL" -C "$PX4_PREBUILT_DIR"
        fi
      fi
    fi
    if [ -n "$PX4_PREBUILT_DIR" ] && [ -d "$PX4_PREBUILT_DIR/px4_msgs" ]; then
      args+=(--px4-prebuilt "$PX4_PREBUILT_DIR")
    else
      echo "[build_app] WARN: no px4_msgs prebuilt — px4_msgs will be built from source and MAY be" >&2
      echo "[build_app]       FastCDR-incompatible with the board (see external/px4_msgs_prebuilt/README.md)." >&2
    fi
    exec "$PLATFORM/tools/cross_build_ros.sh" "${args[@]}"
    ;;
  deploy)
    # U2: agent payload deploy via the CANONICAL platform deployer — adds the closure
    # verification (exact fresh-stage set vs build-time stamp) BEFORE the hardened
    # product path (deploy_ca55.sh: atomic swap + /proc/maps verify) runs. Host must
    # be EXPLICIT (deploy_board refuses default-host deploys).
    [ -n "${RZV_TARGET_HOST:-}" ] || { echo "deploy: set RZV_TARGET_HOST=<board-ip> (explicit host required)" >&2; exit 4; }
    exec "$PLATFORM/tools/deploy_board.sh" drone ca55 --product-root "$PRODUCT_ROOT" \
         --host "$RZV_TARGET_HOST" ${RZV_TARGET_USER:+--user "$RZV_TARGET_USER"}
    ;;
  deploy-ros)
    # ROS closure deploy (host ELF arch gate + tar+scp + retire-removed-pkgs + post-deploy interface
    # verify). Gated; no reboot/arm. Run `ros-board` first.
    exec "$PRODUCT_ROOT/board/ca55/deploy_ros.sh"
    ;;
  *)
    echo "usage: tools/build_app.sh {ros|ros-board|agent|model|all|deploy|deploy-ros}" >&2
    exit 2
    ;;
esac
