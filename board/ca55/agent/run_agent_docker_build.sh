#!/usr/bin/env bash
# run_agent_docker_build.sh — ONE-CLICK build of CustomXRCEAgent (drone) inside the official Renesas
# cross-build Docker image. No host Poky SDK, no SDK install — just Docker.
#
#   ./run_agent_docker_build.sh                 # build (installs sysroot deps, mounts TVM, builds)
#   ./run_agent_docker_build.sh --update        # git pull --ff-only + submodule update, then build
#   ./run_agent_docker_build.sh --pull          # docker pull the image first, then build
#   ./run_agent_docker_build.sh --clean         # wipe + rebuild the XRCE SuperBuild from scratch
#   ./run_agent_docker_build.sh --no-deps       # skip the sysroot dev-pkg install (image already baked)
#
# The image is PUBLIC — no GitHub login:  docker pull ghcr.io/renesas-rdk/rzv2h_ubuntu_xbuild:latest
#
# WHAT THIS DOES (the verified recipe, validated on RDK .141 2026-06-17):
#   1. (--update) refresh sources: git pull + submodule update --init --recursive
#   2. install the drone AI dev packages the stock image's ARM64 sysroot is MISSING
#      (gstreamer/glib/turbojpeg/jpeg dev) via the image's arm64-chroot apt   [needs --privileged]
#   3. cross-build the agent: platform tools/build.sh --component agent, with the Docker toolchain
#      (CC/CXX/SDKTARGETSYSROOT) so build_agent_core.sh runs in Docker mode (NO Poky sourced)
#
#   Output:  board/ca55/agent/build_platform/CustomXRCEAgent  (ELF aarch64, interp /lib/ld-linux-aarch64.so.1)
#            board/ca55/agent/build_micro_xrce_canonical/...   (FastDDS 3.6.1 / FastCDR 2.2.7 / agent lib)
#
# WHY mount the PRODUCT ROOT (+ the TVM tree): the build is platform-driven
# (src/renesas-robotics-platform/tools/build.sh) and the drone preset needs the DRP-AI runtime at
# ${PRODUCT_ROOT}/../rzv_drp-ai_tvm — both must be visible inside the container.
#
# NOTE: this builds the FULL drone agent (DRP-AI + GStreamer H.264). Installing the sysroot deps under
# qemu takes a few minutes per run — bake them into a derived image and pass --no-deps to skip.
set -euo pipefail

IMAGE="ghcr.io/renesas-rdk/rzv2h_ubuntu_xbuild:latest"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PRODUCT_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"          # board/ca55/agent → product root
CONTAINER_PROJECT="/workspace/project"
# DRP-AI TVM tree: products/drone.yaml sets RZV_DRP_TVM_DIR=${PRODUCT_ROOT}/../rzv_drp-ai_tvm,
# which resolves to /workspace/rzv_drp-ai_tvm inside the container — mount the host tree there.
TVM_HOST="$(cd "$PRODUCT_ROOT/.." 2>/dev/null && cd rzv_drp-ai_tvm 2>/dev/null && pwd || true)"

RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'; NC='\033[0m'
log_info(){ echo -e "${GREEN}[INFO]${NC}  $*"; }
log_warn(){ echo -e "${YELLOW}[WARN]${NC}  $*"; }
log_err(){  echo -e "${RED}[ERROR]${NC} $*" >&2; }

# Pin/clean guards default to ENFORCED (Codex review #2): the one-click path must NOT silently
# produce an unpinned or dirty binary. Use the explicit dev flags to relax them.
DO_UPDATE=0 PULL_IMAGE=0 CLEAN=0 NO_DEPS=0 ALLOW_DIRTY=0 ALLOW_PIN_MISMATCH=0
for a in "$@"; do case "$a" in
  --update)             DO_UPDATE=1 ;;
  --pull)               PULL_IMAGE=1 ;;
  --clean)              CLEAN=1 ;;
  --no-deps)            NO_DEPS=1 ;;
  --allow-dirty)        ALLOW_DIRTY=1 ;;
  --allow-pin-mismatch) ALLOW_PIN_MISMATCH=1 ;;
  *) log_err "unknown option: $a"
     echo "usage: $0 [--update] [--pull] [--clean] [--no-deps] [--allow-dirty] [--allow-pin-mismatch]"; exit 1 ;;
esac; done

# 1) refresh sources (one-click auto-pull)
if [ "$DO_UPDATE" = 1 ]; then
  log_info "updating sources (git pull + submodules)…"
  git -C "$PRODUCT_ROOT" pull --ff-only
  git -C "$PRODUCT_ROOT" submodule update --init --recursive
fi

[ -f "$PRODUCT_ROOT/src/renesas-robotics-platform/tools/build.sh" ] || {
  log_err "platform submodule missing — run: git -C '$PRODUCT_ROOT' submodule update --init --recursive"; exit 1; }
[ -n "$TVM_HOST" ] || log_warn "rzv_drp-ai_tvm not found next to the product root — the drone AI build will fail without it."

if [ "$PULL_IMAGE" = 1 ] || ! docker image inspect "$IMAGE" &>/dev/null; then
  log_info "pulling $IMAGE (one-time, large)…"; docker pull "$IMAGE"
fi

# build dev-pkg install snippet (skipped with --no-deps)
DEPS_CMD=':'
[ "$NO_DEPS" = 0 ] && DEPS_CMD='echo "### install drone AI dev deps into sysroot (image gap)"
  arm64-chroot apt-get update -qq >/dev/null 2>&1
  arm64-chroot apt-get install -y -qq libglib2.0-dev libgstreamer1.0-dev \
    libgstreamer-plugins-base1.0-dev libturbojpeg0-dev libjpeg-turbo8-dev >/dev/null 2>&1
  echo "### deps installed"'

TVM_MOUNT=(); [ -n "$TVM_HOST" ] && TVM_MOUNT=(-v "$TVM_HOST:/workspace/rzv_drp-ai_tvm:ro")

# Provenance (printed so a one-click build is never mistaken for a blessed pinned build).
PLAT_HEAD="$(git -C "$PRODUCT_ROOT/src/renesas-robotics-platform" rev-parse HEAD 2>/dev/null || echo '?')"
PLAT_DIRTY="$(git -C "$PRODUCT_ROOT/src/renesas-robotics-platform" status --porcelain 2>/dev/null | head -1)"
PIN_SHA="$(git -C "$PRODUCT_ROOT" rev-parse :src/renesas-robotics-platform 2>/dev/null || echo '?')"
log_info "platform HEAD=$PLAT_HEAD  product pin=$PIN_SHA  dirty=$([ -n "$PLAT_DIRTY" ] && echo yes || echo no)"
[ "$ALLOW_DIRTY" = 1 ] && log_warn "ALLOW_DIRTY=1 (dirty platform tree permitted — DEV build, not release)"
[ "$ALLOW_PIN_MISMATCH" = 1 ] && log_warn "ALLOW_PIN_MISMATCH=1 (platform HEAD may differ from product pin — DEV build)"

log_info "building CustomXRCEAgent (drone) — Docker toolchain, no Poky…"
docker run --rm --privileged \
  -v "$PRODUCT_ROOT:$CONTAINER_PROJECT" \
  "${TVM_MOUNT[@]}" \
  -e RZV2H_AGENT_TOOLCHAIN_MODE=docker \
  -e CC=aarch64-linux-gnu-gcc -e CXX=aarch64-linux-gnu-g++ \
  -e SDKTARGETSYSROOT=/opt/arm64_sysroot \
  -e CLEAN_XRCE_SUPERBUILD="$CLEAN" \
  -e ALLOW_DIRTY="$ALLOW_DIRTY" -e ALLOW_PIN_MISMATCH="$ALLOW_PIN_MISMATCH" \
  "$IMAGE" bash -lc "
    set -e
    $DEPS_CMD
    git config --global --add safe.directory '*'
    cd $CONTAINER_PROJECT
    bash src/renesas-robotics-platform/tools/build.sh --product drone --component agent --product-root $CONTAINER_PROJECT
  "

BIN="$PRODUCT_ROOT/board/ca55/agent/build_platform/CustomXRCEAgent"
log_info "BUILD OK (platform $PLAT_HEAD) → $BIN"
file "$BIN" 2>/dev/null || true
log_info "Before deploying to a board, run the runtime-closure preflight:"
log_info "  src/renesas-robotics-platform/tools/check-agent-runtime-closure.sh $BIN board/ca55/agent/build_micro_xrce_canonical <board-ip>"
