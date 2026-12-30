#!/bin/bash
# prepare_board.sh — Complete RZ/V2H drone board preparation
#
# Covers CR8 (PX4 firmware) + CA55 (XRCE-DDS agent, ROS 2, DRP-AI) in one shot.
# Works in two modes:
#
#   SSH mode  (board running, connected via Ethernet — default)
#     ./prepare_board.sh all
#     ./prepare_board.sh cr8          # firmware only
#     ./prepare_board.sh ca55         # agent + libs + systemd only
#     ./prepare_board.sh ros2         # ROS 2 workspace only
#     ./prepare_board.sh check        # report what's deployed / what's missing
#
#   SD card mode  (card in USB reader on build host — no board required)
#     ./prepare_board.sh --sdcard /dev/sdX partition   # create p3 if missing
#     ./prepare_board.sh --sdcard /dev/sdX all         # full deploy to mounted card
#     ./prepare_board.sh --sdcard /dev/sdX check       # inspect partition table
#
#   Pack mode  (create self-contained tarball for field install without build env)
#     ./prepare_board.sh --pack all   # creates board_deploy.tar.gz in repo root
#
# Options:
#   --host IP       SSH target board IP   (default: $RDK_IP or 192.168.1.100)
#   --user USER     SSH user              (default: root)
#   --sdcard DEV          SD card block device  (e.g. /dev/sdc)
#   --yes-destroy-sdcard  Required for 'partition' (creates/formats p3); safety gate
#   --pack                Also produce board_deploy.tar.gz
#   --dry-run             Print what would be done, make no changes
#   -h|--help       Show this help
#
# Build prerequisites — run before this script:
#   ./compile.sh build                            # CR8 firmware
#   tools/build_app.sh agent                      # CA55 agent + libs (platform core)
#   (optional) tools/build_app.sh ros             # ROS 2 workspace → board/ca55/ros2_ws/install
#
# See docs/storage.md for the complete SD card file manifest.

set -euo pipefail

# ── Repo layout (7c cutover) ──────────────────────────────────────────────────
# The CA55 app source + agent/ROS build now live in the platform-consuming board/ca55 tree (built
# by tools/build_app.sh). ca55_stack is retired — none of these paths point into it any more.
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CA55="$REPO/board/ca55"                  # was $REPO/ca55_stack
AGENT_DIR="$CA55/agent"                  # tools/build_app.sh agent → build_platform/CustomXRCEAgent
SYSTEMD_SRC="$CA55/systemd"
# ROS 2 merge-install tree: tools/build_app.sh ros writes board/ca55/ros2_ws/install (--ros-out).
# Override with --ros-install <path> (or RZV_ROS_INSTALL) to deploy a pre-staged tree.
ROS_INSTALL="${RZV_ROS_INSTALL:-$CA55/ros2_ws/install}"
ROS2_WS="$CA55/ros2_ws"                  # kept for log messages; the install tree is $ROS_INSTALL
# DRP-AI model artifacts + TVM runtime libs are NOT sourced from ca55_stack. Models come from the
# platform model pipeline (src/renesas-robotics-platform/models + tools/drpai/fetch_model.py); the DRP-AI TVM
# runtime libs from the TVM tree. Fail-closed: deploy warns loudly + skips when a source is absent
# (it never silently ships an empty model set). Override the staging dirs via env.
PREBUILT="${RZV_PREBUILT_DIR:-$CA55/prebuilt}"        # models/<name>/ + lib/aarch64/ staging
RZV_DRP_TVM_DIR="${RZV_DRP_TVM_DIR:-$REPO/../rzv_drp-ai_tvm}"

# Build outputs
CR8_ITCM="$REPO/Debug/rzv2h_px4_freertos_itcm.bin"
CR8_SDRAM="$REPO/Debug/rzv2h_px4_freertos_sdram.bin"
CR8_STAMP="$REPO/Debug/BUILD_TYPE_STAMP"

# PR-R2/R4 (platform docs/cr8-relwithdebinfo-migration-plan.md): the 'Debug/' path
# name is NOT provenance. compile.sh's fw-gate writes BUILD_TYPE_STAMP next to the
# bins; we refuse to ship a CR8 artifact whose stamp is missing, mismatched against
# the expected family (default RelWithDebInfo since PR-R4; CMAKE_BUILD_TYPE=Debug
# selects the legacy row explicitly), or gated under OVERRIDE — unless
# RZV_FW_GATE_OVERRIDE=1 is set explicitly.
verify_build_type_stamp_cr8() {
    local fail=0 why=""
    if [[ ! -f "$CR8_STAMP" ]]; then
        fail=1; why="BUILD_TYPE_STAMP missing (run ./compile.sh build)"
    else
        local s_type s_md5
        s_type=$(grep -m1 '^TYPE=' "$CR8_STAMP" | cut -d= -f2-)
        s_md5=$(grep -m1 '^SDRAM_MD5=' "$CR8_STAMP" | cut -d= -f2-)
        local want_type="${CMAKE_BUILD_TYPE:-RelWithDebInfo}"   # PR-R4: match the new compile.sh default (no hidden env needed); CMAKE_BUILD_TYPE=Debug still selects the legacy row explicitly
        [[ "$s_type" != "$want_type" ]] && { fail=1; why="stamp TYPE='$s_type' != expected '$want_type'"; }
        [[ "$s_md5" != "$(md5sum "$CR8_SDRAM" | cut -c1-32)" ]] && { fail=1; why="sdram md5 != stamped md5 (artifact changed since gating)"; }
        grep -q '^GATE=override$' "$CR8_STAMP" && [[ "${RZV_FW_GATE_OVERRIDE:-0}" != "1" ]] && { fail=1; why="artifact gated under OVERRIDE"; }
        # Structural provenance recompute (verify in deploy paths where
        # practical — the analyzer + build trees live in this repo, so it is).
        local s_man cur_man
        s_man=$(grep -m1 '^MANIFEST_MD5=' "$CR8_STAMP" | cut -d= -f2-)
        if [[ -f "$REPO/px4/build/rzv/libpx4.a" ]]; then
            cur_man=$(ar t "$REPO/px4/build/rzv/libpx4.a" | sort | md5sum | cut -c1-32)
            [[ "$s_man" != "$cur_man" ]] && { fail=1; why="libpx4.a manifest != stamped ($s_man -> $cur_man)"; }
        else
            fail=1; why="px4/build/rzv/libpx4.a missing (cannot recompute manifest)"
        fi
        local analyzer="$REPO/src/renesas-robotics-platform/tools/relwithdebinfo/analyze_flags.py"
        local s_pxd cur_pxd
        s_pxd=$(grep -m1 '^PX4_FLAG_DIGEST=' "$CR8_STAMP" | cut -d= -f2-)
        if [[ -f "$analyzer" && -f "$REPO/px4/build/rzv/compile_commands.json" ]] && command -v python3 >/dev/null 2>&1; then
            cur_pxd=$(python3 "$analyzer" "$REPO/px4/build/rzv/compile_commands.json" "pack-verify-px4" --digest 2>/dev/null | grep -m1 '^DIGEST=' | cut -d= -f2-)
            [[ -n "$cur_pxd" && "$s_pxd" != "$cur_pxd" ]] && { fail=1; why="px4 flag digest != stamped (flags changed since gating)"; }
        else
            fail=1; why="analyzer/compile DB unavailable (cannot recompute flag digest)"
        fi
    fi
    if [[ "$fail" == "1" ]]; then
        if [[ "${RZV_FW_GATE_OVERRIDE:-0}" == "1" ]]; then
            log_warn "stamp-gate: $why — proceeding (RZV_FW_GATE_OVERRIDE=1)."
            return 0
        fi
        die "stamp-gate: $why — refusing to ship CR8 firmware (RZV_FW_GATE_OVERRIDE=1 to bypass EXPLICITLY)"
    fi
    ok "stamp-gate: CR8 artifact provenance verified (${CMAKE_BUILD_TYPE:-RelWithDebInfo})"
}
# Consume-platform build outputs (drone C2: in-repo agent + own Micro-XRCE submodule removed).
AGENT_BIN="$AGENT_DIR/build_platform/CustomXRCEAgent"
AGENT_START="$SYSTEMD_SRC/xrce_agent_start.sh"
AGENT_DROPIN="$SYSTEMD_SRC/custom_xrce_agent.service.d/fastdds-version.conf"  # tracked single source
MICRO_BUILD="$AGENT_DIR/build_micro_xrce_canonical"

# ── On-board target paths (must match U-Boot and systemd expectations) ────────
B_CR8_DIR="/boot/cr8_data"          # p2 rootfs — U-Boot loads ITCM+SDRAM from here
B_DRONE_DATA="/drone-data/cr8_data" # p3 data  — U-Boot loads params/config/extras
B_DRONE_ETC="$B_DRONE_DATA/etc"
B_BIN="/usr/bin"
B_AGENT_LIBS="/home/root/agent_libs"  # FastDDS 3.6 coexistence — see docs/storage.md
B_ROS2="/home/root/ros2_active_track"
B_POSE_MODEL="/home/root/ai_models/yolov8s_pose_wo_post"
B_MODELS="/home/root/ai_models/yolov8n"
B_DRPAI_LIBS="/usr/lib"
B_SYSTEMD="/etc/systemd/system"
B_ENV_FILE="/etc/default/custom_xrce_agent"
B_SERVICE="custom_xrce_agent"

# SD card partition numbers
P2_NUM=2  # ext4 rootfs  (Yocto image)
P3_NUM=3  # ext4 data    (drone-data, created by this script if absent)
P3_LABEL="drone-data"

# ── Defaults ─────────────────────────────────────────────────────────────────
TARGET_HOST="${RDK_IP:-192.168.1.100}"
TARGET_USER="root"
SSH_OPTS="-o StrictHostKeyChecking=no -o ConnectTimeout=10"
SDCARD=""
SDCARD_YES=false
DO_PACK=false
DRY_RUN=false
ALLOW_MISSING_AI=false   # ros2/all fail CLOSED on missing ROS/model/DRP unless this is set
COMMAND="all"

# ── Colours ───────────────────────────────────────────────────────────────────
RED='\033[0;31m'; GREEN='\033[0;32m'; YELLOW='\033[1;33m'
BLUE='\033[0;34m'; BOLD='\033[1m'; NC='\033[0m'
log_info()  { echo -e "${GREEN}[INFO]${NC}  $*"; }
log_warn()  { echo -e "${YELLOW}[WARN]${NC}  $*"; }
log_error() { echo -e "${RED}[ERROR]${NC} $*"; }
log_step()  { echo -e "${BLUE}[STEP]${NC}  $*"; }
log_dry()   { echo -e "${YELLOW}[DRY]${NC}   would: $*"; }
log_skip()  { echo -e "${YELLOW}[SKIP]${NC}  $*"; }
ok()        { echo -e "  ${GREEN}✓${NC} $*"; }
missing()   { echo -e "  ${RED}✗${NC} $*"; }
warn_item() { echo -e "  ${YELLOW}⚠${NC} $*"; }

die() { log_error "$*"; exit 1; }

# ── Argument parsing ──────────────────────────────────────────────────────────
while [[ $# -gt 0 ]]; do
    case "$1" in
        --host)     TARGET_HOST="$2"; shift 2 ;;
        --user)     TARGET_USER="$2"; shift 2 ;;
        --ros-install) ROS_INSTALL="$2"; shift 2 ;;   # override the ROS 2 merge-install tree to deploy
        --allow-missing-ai) ALLOW_MISSING_AI=true; shift ;;  # downgrade fail-closed AI deploy to skip
        --sdcard)            SDCARD="$2";     shift 2 ;;
        --yes-destroy-sdcard) SDCARD_YES=true; shift   ;;
        --pack)              DO_PACK=true;    shift   ;;
        --dry-run)  DRY_RUN=true;     shift   ;;
        -h|--help)
            sed -n '2,35p' "$0" | sed 's/^# \?//'
            exit 0 ;;
        partition|check|cr8|ca55|ros2|all)
            COMMAND="$1"; shift ;;
        *) die "Unknown argument: $1  (run with --help)" ;;
    esac
done
TARGET_ID="${TARGET_USER}@${TARGET_HOST}"

# ── Generic helpers ──────────────────────────────────────────────────────────
rssh() {
    if $DRY_RUN; then log_dry "ssh ${TARGET_ID}: $*"; return 0; fi
    # shellcheck disable=SC2086
    ssh $SSH_OPTS "${TARGET_ID}" "$@"
}
rscp_file() {
    local src="$1" dest_dir="$2"
    if $DRY_RUN; then log_dry "scp $(basename "$src") → ${TARGET_ID}:${dest_dir}/"; return 0; fi
    # shellcheck disable=SC2086
    scp $SSH_OPTS "$src" "${TARGET_ID}:${dest_dir}/"
}
# Sync a directory's CONTENTS into a board path. Yocto-safe: tar over ssh — the
# board has NO rsync (measured on both boards), so the old rsync_dir could never
# work against a stock image; it was also double-broken (callers prefixed dest
# with TARGET_ID and the body prefixed it AGAIN). dest is a PLAIN board path.
sync_dir_ssh() {
    local src="$1" dest="$2"
    if $DRY_RUN; then log_dry "tar-sync $src → ${TARGET_ID}:${dest}"; return 0; fi
    rssh "mkdir -p '$dest'"
    # shellcheck disable=SC2086
    tar -C "$src" -czf - . | ssh $SSH_OPTS "${TARGET_ID}" "tar -xzf - -C '$dest'"
}

# Stage the canonical agent lib set (microxrce + FastDDS 3.6.1 + FastCDR 2.2.7 + libssl/libcrypto)
# via board/ca55/deploy_ca55.sh stage — the SINGLE source of the deploy lib set (incl. libssl/libcrypto, which
# the old glob missed). Host-side only (safe under --dry-run); hard-fails if the SuperBuild isn't built.
AGENT_STAGE_DIR=""
collect_agent_libs() {
    if [[ -z "$AGENT_STAGE_DIR" ]]; then
        AGENT_STAGE_DIR="$(mktemp -d)"
        # Graceful (no die): a failed stage leaves an empty set → callers report "missing"/die as they see fit.
        ( "$CA55/deploy_ca55.sh" stage "$AGENT_STAGE_DIR" ) >&2 \
            || { rm -rf "$AGENT_STAGE_DIR"; AGENT_STAGE_DIR="$(mktemp -d)"; }
    fi
    find "$AGENT_STAGE_DIR" -maxdepth 1 \( -type f -o -type l \) -name 'lib*.so*' 2>/dev/null
}

# ════════════════════════════════════════════════════════════════════════════
#  check — report what's built locally and what's deployed on the board
# ════════════════════════════════════════════════════════════════════════════
cmd_check() {
    echo ""
    echo -e "${BOLD}── Build artifacts (host) ─────────────────────────────────────────${NC}"
    for f in "$CR8_ITCM" "$CR8_SDRAM" "$AGENT_BIN" "$AGENT_START" \
              "$SYSTEMD_SRC/custom_xrce_agent.service" \
              "$SYSTEMD_SRC/custom_xrce_agent.env"; do
        [[ -f "$f" ]] && ok "$(realpath --relative-to="$REPO" "$f")" \
                      || missing "$(realpath --relative-to="$REPO" "$f" 2>/dev/null || echo "$f")"
    done

    local lib_count=0
    while IFS= read -r lib; do
        ok "$(basename "$lib")"; lib_count=$(( lib_count + 1 ))
    done < <(collect_agent_libs)
    [[ $lib_count -eq 0 ]] && missing "agent libs (FastDDS 3.6 + microxrcedds) — run tools/build_app.sh agent"

    [[ -d "$ROS_INSTALL" ]] && ok "ros2_ws/install/" || warn_item "ros2_ws/install/ not built"
    [[ -d "$PREBUILT/models/yolov8s_pose_wo_post" ]] && ok "third_party_bin/models/yolov8s_pose_wo_post/ (primary)" \
        || missing "third_party_bin/models/yolov8s_pose_wo_post/ — gesture will silently fall back to detect-only"
    [[ -d "$PREBUILT/models/yolov8n" ]] && ok "third_party_bin/models/yolov8n/ (fallback)" \
                                         || warn_item "third_party_bin/models/yolov8n/ missing"
    [[ -d "$PREBUILT/lib/aarch64" ]] && ok "third_party_bin/lib/aarch64/" \
                                      || warn_item "third_party_bin/lib/aarch64/ missing"

    if [[ -n "$SDCARD" ]]; then
        echo ""
        echo -e "${BOLD}── SD card partitions ($SDCARD) ───────────────────────────────────${NC}"
        check_sdcard_partitions
        return
    fi

    echo ""
    echo -e "${BOLD}── Board ${TARGET_ID} ─────────────────────────────────────────────${NC}"
    if ! rssh "true" 2>/dev/null; then
        log_warn "Cannot reach ${TARGET_ID} — skipping board check"
        return 0
    fi
    rssh "
        check() { [ -e \"\$1\" ] && echo \"OK \$1\" || echo \"XX \$1\"; }
        check ${B_CR8_DIR}/rzv2h_px4_freertos_itcm.bin
        check ${B_CR8_DIR}/rzv2h_px4_freertos_sdram.bin
        check ${B_BIN}/CustomXRCEAgent
        check ${B_BIN}/xrce-agent-start
        check ${B_AGENT_LIBS}/libfastdds.so.3.6.1.0
        check ${B_AGENT_LIBS}/libmicroxrcedds_agent.so
        check ${B_SYSTEMD}/${B_SERVICE}.service
        check ${B_SYSTEMD}/${B_SERVICE}.service.d/fastdds-version.conf
        check ${B_SYSTEMD}/ros2-gesture.service
        check ${B_ENV_FILE}
        check /home/root/fastdds_lo.xml
        check ${B_DRONE_ETC}/config.txt
        check ${B_DRONE_ETC}/extras.txt
        check ${B_ROS2}/lib/
        check ${B_POSE_MODEL}/mera.plan
        check ${B_MODELS}/mera.plan
    " 2>/dev/null | awk '/^OK/{print "  \033[0;32m✓\033[0m " substr($0,4)}
                         /^XX/{print "  \033[0;31m✗\033[0m " substr($0,4)}'
    rssh "systemctl is-active ${B_SERVICE} 2>/dev/null && \
          echo -e '\n  Service ${B_SERVICE}: \033[0;32mactive\033[0m' || \
          echo -e '\n  Service ${B_SERVICE}: \033[0;31minactive\033[0m'" || true
    rssh "[ -f ${B_SYSTEMD}/${B_SERVICE}.service.d/ros2-gesture-shm.conf ] && \
          echo -e '  \033[0;33m[WARN] gesture SHM mode active (ros2-gesture-shm.conf installed)\033[0m'" \
          2>/dev/null || true
}

# ════════════════════════════════════════════════════════════════════════════
#  deploy_cr8 — CR8 firmware binaries
# ════════════════════════════════════════════════════════════════════════════
deploy_cr8_ssh() {
    log_step "Deploying CR8 firmware → ${TARGET_ID}:${B_CR8_DIR}/"
    [[ -f "$CR8_ITCM" ]]  || die "ITCM binary not found: $CR8_ITCM — run ./compile.sh build"
    [[ -f "$CR8_SDRAM" ]] || die "SDRAM binary not found: $CR8_SDRAM — run ./compile.sh build"
    verify_build_type_stamp_cr8

    rssh "mkdir -p '$B_CR8_DIR'"
    rscp_file "$CR8_ITCM"  "$B_CR8_DIR"
    rscp_file "$CR8_SDRAM" "$B_CR8_DIR"
    # U-Boot-compatible symlinks (legacy names used in some boot scripts)
    rssh "cd '$B_CR8_DIR' && \
          ln -sf rzv2h_px4_freertos_itcm.bin  asxxx_drones_itcm.bin && \
          ln -sf rzv2h_px4_freertos_sdram.bin asxxx_drones_sdram.bin"
    ok "CR8 firmware deployed"
}

deploy_cr8_mount() {
    local root="$1"   # mountpoint of p2
    log_step "Deploying CR8 firmware → ${root}${B_CR8_DIR}/"
    verify_build_type_stamp_cr8
    mkdir -p "${root}${B_CR8_DIR}"
    if $DRY_RUN; then
        log_dry "cp itcm.bin sdram.bin → ${root}${B_CR8_DIR}/"
    else
        cp -v "$CR8_ITCM"  "${root}${B_CR8_DIR}/"
        cp -v "$CR8_SDRAM" "${root}${B_CR8_DIR}/"
        ln -sf rzv2h_px4_freertos_itcm.bin  "${root}${B_CR8_DIR}/asxxx_drones_itcm.bin"
        ln -sf rzv2h_px4_freertos_sdram.bin "${root}${B_CR8_DIR}/asxxx_drones_sdram.bin"
    fi
    ok "CR8 firmware deployed"
}

# ════════════════════════════════════════════════════════════════════════════
#  deploy_drone_data — seed p3 drone-data structure (config + extras stubs)
# ════════════════════════════════════════════════════════════════════════════
seed_drone_data_ssh() {
    log_step "Seeding drone-data on p3 (${B_DRONE_DATA}/)"
    rssh "mkdir -p '${B_DRONE_ETC}' '${B_DRONE_DATA}/log'"
    # Write config/extras only if not already present
    rssh "
        [ -f '${B_DRONE_ETC}/config.txt' ] || cat > '${B_DRONE_ETC}/config.txt' <<'EOF'
# PX4 parameter overrides — loaded by U-Boot before CR8 starts.
# Syntax: param set <NAME> <VALUE>
# Example:
# param set MC_ROLLRATE_P 0.15
EOF
        [ -f '${B_DRONE_ETC}/extras.txt' ] || cat > '${B_DRONE_ETC}/extras.txt' <<'EOF'
# Extra PX4 startup commands — loaded by U-Boot after config.txt.
# CAUTION: 'commander arm -f' bypasses all preflight checks.
# Remove before field flight.
EOF
    "
    ok "drone-data seeded (${B_DRONE_DATA}/)"
}

seed_drone_data_mount() {
    local data="$1"  # mountpoint of p3
    log_step "Seeding drone-data on p3 (${data}/)"
    mkdir -p "${data}/drone-data/cr8_data/etc" "${data}/drone-data/cr8_data/log"
    if ! $DRY_RUN; then
        [[ -f "${data}/drone-data/cr8_data/etc/config.txt" ]] || \
            cat > "${data}/drone-data/cr8_data/etc/config.txt" <<'EOF'
# PX4 parameter overrides — loaded by U-Boot before CR8 starts.
# Syntax: param set <NAME> <VALUE>
EOF
        [[ -f "${data}/drone-data/cr8_data/etc/extras.txt" ]] || \
            cat > "${data}/drone-data/cr8_data/etc/extras.txt" <<'EOF'
# Extra PX4 startup commands — loaded by U-Boot after config.txt.
EOF
    fi
    ok "drone-data structure created"
}

# ════════════════════════════════════════════════════════════════════════════
#  deploy_ca55 — agent binary, FastDDS libs, start wrapper, systemd
# ════════════════════════════════════════════════════════════════════════════
deploy_ca55_ssh() {
    log_step "Deploying CA55 agent stack → ${TARGET_ID}"
    [[ -f "$AGENT_BIN" ]] || die "Agent binary not found: $AGENT_BIN — run tools/build_app.sh agent"
    # A live SSH deploy mutates the board (units + agent payload). Gate it like the agent deploy.
    if ! $DRY_RUN && [[ "${ALLOW_BOARD_DEPLOY:-}" != "true" ]]; then
        die "live CA55 SSH deploy mutates the board — set ALLOW_BOARD_DEPLOY=true (or use --dry-run)"
    fi

    # NOTE: the agent PAYLOAD (libs + binary + xrce-agent-start + fastdds-version drop-in) is NOT
    # copied here — it is delegated at step 7 to board/ca55/deploy_ca55.sh deploy, the single hardened
    # path (tar-preserved symlink chain, .prev rollback, binary backup, fail-closed start+pidof).
    # This function provisions everything ELSE (units/env/aux drop-ins/scripts) FIRST, so the agent's
    # systemctl start at delegation time finds its unit + env in place.

    # 3b. ActiveTrack bringup script (called by active-track.service)
    rscp_file "$SYSTEMD_SRC/start_active_track.sh" "$B_BIN"
    rssh "chmod +x '${B_BIN}/start_active_track.sh'"
    ok "start_active_track.sh deployed"

    # 3c. Follower auto-enable script (called by px4-follower-enable.service)
    rscp_file "$SYSTEMD_SRC/px4-follower-enable.py" "$B_BIN"
    rssh "chmod +x '${B_BIN}/px4-follower-enable.py'"
    ok "px4-follower-enable.py deployed"

    # 4. systemd service file
    rscp_file "$SYSTEMD_SRC/custom_xrce_agent.service" "$B_SYSTEMD"
    ok "custom_xrce_agent.service deployed"

    # 5. Mandatory custom_xrce_agent.service.d drop-ins (installed BEFORE first start):
    #    fastdds-version.conf (LD_LIBRARY_PATH → /home/root/agent_libs; tracked single source),
    #    fastdds-lo.conf (loopback transport — its fastdds_lo.xml is deployed below), cpu-affinity.conf.
    #    ros2-gesture-shm.conf stays OPT-IN (not installed by default).
    rssh "mkdir -p '${B_SYSTEMD}/${B_SERVICE}.service.d'"
    rscp_file "$AGENT_DROPIN" "${B_SYSTEMD}/${B_SERVICE}.service.d"
    ok "fastdds-version.conf drop-in deployed (LD_LIBRARY_PATH → ${B_AGENT_LIBS})"
    rscp_file "$SYSTEMD_SRC/custom_xrce_agent.service.d/fastdds-lo.conf" \
              "${B_SYSTEMD}/${B_SERVICE}.service.d"
    ok "fastdds-lo.conf drop-in deployed (loopback transport)"
    rscp_file "$SYSTEMD_SRC/custom_xrce_agent.service.d/cpu-affinity.conf" \
              "${B_SYSTEMD}/${B_SERVICE}.service.d"
    ok "CPU affinity drop-in deployed (CustomXRCEAgent → CPU3)"

    # 5c. Auxiliary units (active-track, px4-follower, wl-follower, cpu-performance,
    #     px4-follower-enable, ros2-gesture) — copied but left disabled by default;
    #     user enables what they need. cpu-performance is auto-enabled below.
    #     NOTE: ros2-gesture.service uses pose_source:=shm and requires the SHM
    #     drop-in before it can start.  The drop-in is NOT installed here to keep
    #     the default CA55 deploy SHM-optional.  To activate gesture SHM mode:
    #       scp board/ca55/systemd/custom_xrce_agent.service.d/ros2-gesture-shm.conf \
    #           root@BOARD:/etc/systemd/system/custom_xrce_agent.service.d/
    #       ssh root@BOARD "systemctl daemon-reload && systemctl enable --now ros2-gesture.service"
    for unit in active-track.service px4-follower.service px4-follower-enable.service wl-follower.service cpu-performance.service ros2-gesture.service; do
        rscp_file "$SYSTEMD_SRC/$unit" "$B_SYSTEMD"
        ok "$unit deployed"
    done

    # 5d. Cold-boot speed: replace board's stock udhcpc-wlu1.service if present.
    #     Old version had ExecStartPre=/bin/sleep 8 (waste). New polls for
    #     link UP. Only overwrites if the local copy still has the sleep —
    #     leaves user's customisations alone otherwise.
    if rssh "test -f $B_SYSTEMD/udhcpc-wlu1.service && grep -q '^ExecStartPre=/bin/sleep' $B_SYSTEMD/udhcpc-wlu1.service" 2>/dev/null; then
        rscp_file "$SYSTEMD_SRC/udhcpc-wlu1.service" "$B_SYSTEMD"
        ok "udhcpc-wlu1.service patched (sleep 8 → poll-for-link)"
    fi

    # 5e. Cold-boot speed: limit wpa_supplicant scan to non-DFS channels we
    #     actually use (5 GHz UNII-1 + UNII-3 + 2.4 GHz 1/6/11). Saves ~2-3 s
    #     of full-spectrum scan. Idempotent — only adds if not already set.
    rssh 'CFG=/etc/wpa_supplicant/wpa_supplicant-wlu1.conf; if [ -f "$CFG" ] && ! grep -q "^freq_list" "$CFG"; then sed -i "1ifreq_list=5745 5180 5260 5500 5765 5785 5805 2412 2437 2462" "$CFG" && echo "[INFO] freq_list inserted into $CFG"; fi'

    # 5f. journald volatile storage — prevents SD card blocking on CLOCK_REALTIME
    #     backward step (DDS timesync correction → journald rotate → stall →
    #     offboard failsafe).  Overwrites on every deploy to keep in sync with repo.
    rssh "mkdir -p /etc/systemd/journald.conf.d"
    rscp_file "$SYSTEMD_SRC/journald-volatile.conf" "/etc/systemd/journald.conf.d"
    rssh "mv /etc/systemd/journald.conf.d/journald-volatile.conf \
             /etc/systemd/journald.conf.d/volatile-storage.conf"
    rssh "systemctl restart systemd-journald 2>/dev/null || true"
    ok "journald volatile storage configured (no SD card blocking on time jump)"

    # 5g. FastDDS loopback profile (required by active-track + ros2-gesture services)
    rssh "mkdir -p /home/root"
    rscp_file "$SYSTEMD_SRC/fastdds_lo.xml" "/home/root"
    ok "fastdds_lo.xml deployed → /home/root/fastdds_lo.xml"

    # 6. Env file (only if not yet present — preserve user's QGC IP list)
    if rssh "test -f '${B_ENV_FILE}'" 2>/dev/null; then
        log_warn "${B_ENV_FILE} already exists — not overwriting (edit manually to update IPs)"
    else
        rscp_file "$SYSTEMD_SRC/custom_xrce_agent.env" "/etc/default"
        rssh "mv '/etc/default/custom_xrce_agent.env' '${B_ENV_FILE}' 2>/dev/null || true"
        ok "Env file deployed → ${B_ENV_FILE}"
    fi

    # 6b. Cleanup legacy out-of-repo bringup (ros2-drone-follow.service +
    #     start_ros2_pipeline.sh). Conflicts with active-track + px4-follower
    #     (both spawn the same binaries). Idempotent — no-op if already gone.
    rssh "if [ -f /etc/systemd/system/ros2-drone-follow.service ]; then
              systemctl disable --now ros2-drone-follow.service 2>/dev/null || true
              rm -f /etc/systemd/system/ros2-drone-follow.service
              rm -f /home/root/start_ros2_pipeline.sh
              echo '[INFO] Removed legacy ros2-drone-follow.service + start_ros2_pipeline.sh'
          fi"

    # 7. Enable the service + aux units (NOT started here — started by the delegated deploy below).
    rssh "systemctl daemon-reload && \
          systemctl enable '${B_SERVICE}' && \
          systemctl enable --now cpu-performance.service && \
          systemctl enable active-track.service && \
          systemctl enable px4-follower.service && \
          systemctl enable px4-follower-enable.service"
    ok "Service ${B_SERVICE} + aux units enabled (cpu-performance now; active-track/px4-follower on next boot)"

    # 8. Delegate the agent PAYLOAD to the single hardened path (libs+binary+xrce-agent-start+
    #    fastdds-version drop-in, tar-preserved symlink chain, .prev rollback, fail-closed start+pidof
    #    + /proc/maps canonical-lib verify). Units/env/drop-ins are already in place (steps 3b-7), so
    #    the agent's systemctl start succeeds. RZV_TARGET_LIB_DIR stays the canonical /home/root/agent_libs.
    # U2: route through the CANONICAL platform deployer — adds the closure verification
    # (exact fresh-stage set vs the build-time stamp) BEFORE the same hardened
    # deploy_ca55.sh path runs underneath. Host/user forwarded EXPLICITLY.
    local _canonical="$REPO/src/renesas-robotics-platform/tools/deploy_board.sh"
    if $DRY_RUN; then
        log_dry "delegate: RZV_SSH_OPTIONS=... $_canonical drone ca55 --product-root $REPO --host $TARGET_HOST --user $TARGET_USER"
    else
        ( RZV_SSH_OPTIONS="$SSH_OPTS" \
          "$_canonical" drone ca55 --product-root "$REPO" \
              --host "$TARGET_HOST" --user "$TARGET_USER" ) \
            || die "agent payload deploy (deploy_board.sh drone ca55 → deploy_ca55.sh) failed — see its rollback hint"
    fi
    ok "Agent payload deployed + agent verified running (closure-verified, via deploy_board.sh → deploy_ca55.sh)"
}

deploy_ca55_mount() {
    local root="$1"  # mountpoint of p2
    log_step "Deploying CA55 agent stack → ${root}/"
    mkdir -p "${root}${B_AGENT_LIBS}" "${root}${B_BIN}" \
             "${root}${B_SYSTEMD}/${B_SERVICE}.service.d"

    if ! $DRY_RUN; then
        # Libs — cp -a to preserve the .so→.so.3→.so.3.6.1.0 symlink chain (matches stage/deploy)
        while IFS= read -r lib; do cp -a "$lib" "${root}${B_AGENT_LIBS}/"; done \
            < <(collect_agent_libs)
        # Binary
        cp -v "$AGENT_BIN" "${root}${B_BIN}/CustomXRCEAgent"
        chmod +x "${root}${B_BIN}/CustomXRCEAgent"
        # Wrapper
        cp -v "$AGENT_START" "${root}${B_BIN}/xrce-agent-start"
        chmod +x "${root}${B_BIN}/xrce-agent-start"
        # ActiveTrack bringup script
        cp -v "$SYSTEMD_SRC/start_active_track.sh" "${root}${B_BIN}/"
        chmod +x "${root}${B_BIN}/start_active_track.sh"
        # Service
        cp -v "$SYSTEMD_SRC/custom_xrce_agent.service" "${root}${B_SYSTEMD}/"
        # Mandatory drop-ins: fastdds-version (tracked single source) + fastdds-lo + cpu-affinity.
        # ros2-gesture-shm.conf is intentionally NOT copied here — see SSH deploy note.
        cp -v "$AGENT_DROPIN" "${root}${B_SYSTEMD}/${B_SERVICE}.service.d/"
        cp -v "$SYSTEMD_SRC/custom_xrce_agent.service.d/fastdds-lo.conf" \
              "${root}${B_SYSTEMD}/${B_SERVICE}.service.d/"
        cp -v "$SYSTEMD_SRC/custom_xrce_agent.service.d/cpu-affinity.conf" \
              "${root}${B_SYSTEMD}/${B_SERVICE}.service.d/"
        # Auxiliary units (left disabled except cpu-performance)
        for unit in active-track.service px4-follower.service px4-follower-enable.service wl-follower.service cpu-performance.service ros2-gesture.service; do
            cp -v "$SYSTEMD_SRC/$unit" "${root}${B_SYSTEMD}/"
        done
        cp -v "$SYSTEMD_SRC/px4-follower-enable.py" "${root}${B_BIN}/"
        # Boot-speed: replace stock udhcpc-wlu1.service (has sleep 8) if present
        if [[ -f "${root}${B_SYSTEMD}/udhcpc-wlu1.service" ]] && \
           grep -q '^ExecStartPre=/bin/sleep' "${root}${B_SYSTEMD}/udhcpc-wlu1.service"; then
            cp -v "$SYSTEMD_SRC/udhcpc-wlu1.service" "${root}${B_SYSTEMD}/"
        fi
        # Boot-speed: insert freq_list into wpa_supplicant config if missing
        local wpacfg="${root}/etc/wpa_supplicant/wpa_supplicant-wlu1.conf"
        if [[ -f "$wpacfg" ]] && ! grep -q '^freq_list' "$wpacfg"; then
            sed -i '1ifreq_list=5745 5180 5260 5500 5765 5785 5805 2412 2437 2462' "$wpacfg" && \
                echo "[INFO] freq_list inserted into $wpacfg"
        fi
        # Env file
        if [[ ! -f "${root}${B_ENV_FILE}" ]]; then
            cp -v "$SYSTEMD_SRC/custom_xrce_agent.env" "${root}${B_ENV_FILE}"
        else
            log_warn "${root}${B_ENV_FILE} already exists — not overwriting"
        fi
        # FastDDS loopback profile (required by active-track + ros2-gesture services)
        cp -v "$SYSTEMD_SRC/fastdds_lo.xml" "${root}/home/root/fastdds_lo.xml"
        # Enable services (create wants symlinks as systemctl would)
        local wants="${root}${B_SYSTEMD}/multi-user.target.wants"
        mkdir -p "$wants"
        for svc in "${B_SERVICE}.service" cpu-performance.service \
                   active-track.service px4-follower.service px4-follower-enable.service; do
            ln -sf "../${svc}" "${wants}/${svc}" 2>/dev/null || true
        done
    fi
    ok "CA55 agent stack deployed to mount"
}

# ════════════════════════════════════════════════════════════════════════════
#  deploy_ros2 — ROS 2 install tree, DRP-AI libs, AI models (pose primary + yolov8n fallback)
# ════════════════════════════════════════════════════════════════════════════
deploy_ros2_ssh() {
    log_step "Deploying ROS 2 closure → ${TARGET_ID}:${B_ROS2}/ (hardened, fail-closed)"
    # ROS install: delegate to the committed, fail-closed, ELF-arch-gated path — replaces
    # the old rsync (absent on Yocto) + stale target. deploy_ros.sh dies on missing/wrong-arch.
    if [[ -d "$ROS_INSTALL/lib" ]]; then
        # DRY-RUN guard (gap found 2026-06-12: deploy_ros.sh has no dry-run mode and
        # used to run FOR REAL under --dry-run, mutating the board's ROS install).
        if $DRY_RUN; then
            log_dry "delegate: deploy_ros.sh → ${TARGET_ID}:${B_ROS2} (hardened, stop-swap-restart)"
        else
        ( ALLOW_BOARD_DEPLOY=true RZV_TARGET_HOST="$TARGET_HOST" RZV_TARGET_USER="$TARGET_USER" \
          RZV_SSH_OPTIONS="$SSH_OPTS" RZV_ROS_INSTALL="$ROS_INSTALL" \
          "$CA55/deploy_ros.sh" ) || die "ROS closure deploy failed (board/ca55/deploy_ros.sh)"
        fi
    elif $ALLOW_MISSING_AI; then
        log_skip "ROS install missing ($ROS_INSTALL) — skipped (--allow-missing-ai)"
    else
        die "ROS install not found: $ROS_INSTALL — build it first ('tools/build_app.sh ros-board'). Fail-closed; --allow-missing-ai to skip."
    fi

    # DRP-AI runtime libs + DRP-AI models: fail CLOSED for ros2/all unless --allow-missing-ai.
    _ai_missing() {  # $1=label  $2=fix-hint
        if $ALLOW_MISSING_AI; then log_skip "$1 missing — skipped (--allow-missing-ai)";
        else die "$1 missing — $2. Fail-closed; --allow-missing-ai to skip."; fi
    }
    if [[ -d "$PREBUILT/lib/aarch64" ]] && ls "$PREBUILT"/lib/aarch64/*.so* &>/dev/null; then
        sync_dir_ssh "$PREBUILT/lib/aarch64" "${B_DRPAI_LIBS}"
        ok "DRP-AI runtime libs synced"
    else
        _ai_missing "DRP-AI runtime libs ($PREBUILT/lib/aarch64)" "stage from RZV_DRP_TVM_DIR ($RZV_DRP_TVM_DIR)"
    fi

    if [[ -d "$PREBUILT/models/yolov8s_pose_wo_post" ]]; then
        rssh "mkdir -p '$B_POSE_MODEL'"
        sync_dir_ssh "$PREBUILT/models/yolov8s_pose_wo_post" "${B_POSE_MODEL}"
        ok "YOLOv8s-pose model synced (primary)"
    else
        _ai_missing "pose model yolov8s_pose_wo_post" "fetch via platform tools/drpai/fetch_model.py (model_locks.pose)"
    fi
    if [[ -d "$PREBUILT/models/yolov8n" ]]; then
        rssh "mkdir -p '$B_MODELS'"
        sync_dir_ssh "$PREBUILT/models/yolov8n" "${B_MODELS}"
        ok "YOLOv8n model synced (fallback)"
    else
        _ai_missing "yolov8n model (detector)" "fetch via platform tools/drpai/fetch_model.py (model_locks.detector)"
    fi
}

deploy_ros2_mount() {
    local root="$1"
    log_step "Deploying ROS 2 workspace → ${root}${B_ROS2}/"
    if [[ -d "$ROS_INSTALL" ]]; then
        mkdir -p "${root}${B_ROS2}"
        if ! $DRY_RUN; then
            cp -a "$ROS_INSTALL/." "${root}${B_ROS2}/"
        fi
        ok "ROS 2 install tree copied"
    else
        log_skip "ros2_ws/install/ not built — skipping"
    fi
    if [[ -d "$PREBUILT/models/yolov8s_pose_wo_post" ]]; then
        mkdir -p "${root}${B_POSE_MODEL}"
        if ! $DRY_RUN; then cp -a "$PREBUILT/models/yolov8s_pose_wo_post/." "${root}${B_POSE_MODEL}/"; fi
        ok "YOLOv8s-pose model copied (primary)"
    else
        log_warn "third_party_bin/models/yolov8s_pose_wo_post/ missing — gesture will silently fall back to detect-only"
    fi
    if [[ -d "$PREBUILT/models/yolov8n" ]]; then
        mkdir -p "${root}${B_MODELS}"
        if ! $DRY_RUN; then cp -a "$PREBUILT/models/yolov8n/." "${root}${B_MODELS}/"; fi
        ok "YOLOv8n model copied (fallback)"
    fi
    if [[ -d "$PREBUILT/lib/aarch64" ]] && ls "$PREBUILT"/lib/aarch64/*.so* &>/dev/null; then
        if ! $DRY_RUN; then mkdir -p "${root}${B_DRPAI_LIBS}"; cp -a "$PREBUILT/lib/aarch64/." "${root}${B_DRPAI_LIBS}/"; fi
        ok "DRP-AI libs copied"
    fi
}

# ════════════════════════════════════════════════════════════════════════════
#  SD card helpers
# ════════════════════════════════════════════════════════════════════════════
require_root() {
    [[ $EUID -eq 0 ]] || die "--sdcard operations require root (run with sudo)"
}

check_sdcard_partitions() {
    require_root
    local dev="$SDCARD"
    [[ -b "$dev" ]] || die "Not a block device: $dev"
    echo ""
    lsblk -o NAME,SIZE,FSTYPE,LABEL,MOUNTPOINT "$dev"
    echo ""
    local p3="${dev}${P3_NUM}"
    # Handle devices like /dev/mmcblkXpY vs /dev/sdXY
    [[ "$dev" == *mmcblk* || "$dev" == *nvme* ]] && p3="${dev}p${P3_NUM}"
    if [[ -b "$p3" ]]; then
        ok "p${P3_NUM} (drone-data) exists: $p3"
        local fstype; fstype=$(blkid -o value -s TYPE "$p3" 2>/dev/null || echo "unknown")
        [[ "$fstype" == "ext4" ]] && ok "  fstype: ext4" || warn_item "  fstype: $fstype (expected ext4)"
    else
        missing "p${P3_NUM} (drone-data) — run: $0 --sdcard $dev partition"
    fi
}

assert_sdcard_safe() {
    local dev="$1"
    # Reject if ANY partition/child of this device is currently mounted.
    # Use lsblk to enumerate all children (partitions, dm nodes, etc.) and check
    # each for a mountpoint — more robust than findmnt grep for LVM/RAID/loop.
    local mounted_children
    mounted_children=$(lsblk -nrpo NAME,MOUNTPOINT "$dev" 2>/dev/null | \
                       awk '$2 != "" {print $1 " → " $2}')
    if [[ -n "$mounted_children" ]]; then
        echo ""
        echo -e "${RED}ABORT: $dev has mounted children:${NC}"
        echo "$mounted_children"
        die "Refusing to partition a device with mounted partitions — unmount first"
    fi
    # Print device layout so user can verify before committing
    echo ""
    lsblk -o NAME,SIZE,FSTYPE,LABEL,MOUNTPOINT "$dev"
    echo ""
    $SDCARD_YES || die "Destructive sdcard operation on $dev requires --yes-destroy-sdcard flag"
}

partition_sdcard() {
    require_root
    local dev="$SDCARD"
    [[ -b "$dev" ]] || die "Not a block device: $dev"

    # Determine partition device naming convention
    local p3="${dev}${P3_NUM}"
    [[ "$dev" == *mmcblk* || "$dev" == *nvme* ]] && p3="${dev}p${P3_NUM}"

    if [[ -b "$p3" ]]; then
        log_warn "Partition p${P3_NUM} already exists ($p3) — nothing to do"
        log_warn "To reformat: sudo mkfs.ext4 -L ${P3_LABEL} $p3"
        return 0
    fi

    # Only validate and require confirmation when we are about to write to the disk
    assert_sdcard_safe "$dev"

    command -v parted &>/dev/null || die "'parted' not found — sudo apt-get install parted"

    log_step "Creating p${P3_NUM} on $dev (using all remaining space)..."
    if $DRY_RUN; then
        log_dry "parted $dev mkpart primary ext4 <end_of_p2> 100%"
        log_dry "mkfs.ext4 -L ${P3_LABEL} ${p3}"
        return 0
    fi

    # Find end of p2 to start p3 right after it
    local p2_end
    p2_end=$(parted -s "$dev" unit MiB print | awk '/^ *2 /{print $3}' | tr -d 'MiB')
    [[ -n "$p2_end" ]] || die "Could not determine end of p2 on $dev (parted output unexpected)"

    parted -s "$dev" mkpart primary ext4 "${p2_end}MiB" 100%
    partprobe "$dev" 2>/dev/null || true
    sleep 2  # let kernel re-read partition table

    [[ -b "$p3" ]] || die "Partition $p3 not seen after partprobe — check $dev manually"
    mkfs.ext4 -L "$P3_LABEL" "$p3"
    ok "Partition p${P3_NUM} created and formatted as ext4 ($p3)"
    echo ""
    echo "  Next: $0 --sdcard $dev all"
}

# Mount p2 + p3 from SDCARD, run $1 (a shell function name), unmount
with_sdcard_mounts() {
    local fn="$1"  # deploy_cr8_mount | deploy_ca55_mount | deploy_ros2_mount
    require_root
    local dev="$SDCARD"
    [[ -b "$dev" ]] || die "Not a block device: $dev"

    local p2="${dev}${P2_NUM}"
    local p3="${dev}${P3_NUM}"
    [[ "$dev" == *mmcblk* || "$dev" == *nvme* ]] && \
        p2="${dev}p${P2_NUM}" && p3="${dev}p${P3_NUM}"

    [[ -b "$p2" ]] || die "p${P2_NUM} not found ($p2) — Yocto rootfs must be flashed first"
    [[ -b "$p3" ]] || die "p${P3_NUM} not found ($p3) — run: $0 --sdcard $dev partition"

    local mnt_root; mnt_root=$(mktemp -d /tmp/board_p2_XXXXXX)
    local mnt_data; mnt_data=$(mktemp -d /tmp/board_p3_XXXXXX)
    trap 'umount "$mnt_root" 2>/dev/null; umount "$mnt_data" 2>/dev/null; rm -rf "$mnt_root" "$mnt_data"' EXIT

    mount -t ext4 "$p2" "$mnt_root"
    mount -t ext4 "$p3" "$mnt_data"
    log_info "Mounted: $p2 → $mnt_root | $p3 → $mnt_data"

    "$fn" "$mnt_root" "$mnt_data"

    sync
    umount "$mnt_root"
    umount "$mnt_data"
    rm -rf "$mnt_root" "$mnt_data"
    trap - EXIT
    ok "SD card unmounted cleanly"
}

deploy_all_to_mounts() {
    local root="$1" data="$2"
    deploy_cr8_mount "$root"
    seed_drone_data_mount "$data"
    deploy_ca55_mount "$root"
    deploy_ros2_mount "$root"
}

# ════════════════════════════════════════════════════════════════════════════
#  --pack — self-contained field deployment tarball
# ════════════════════════════════════════════════════════════════════════════
build_pack() {
    local pack_dir="$REPO/board_deploy"
    local pack_tar="$REPO/board_deploy.tar.gz"
    log_step "Building field tarball → $pack_tar"
    rm -rf "$pack_dir"

    # Mirror on-board paths so install.sh is a simple cp -r
    mkdir -p \
        "$pack_dir$B_CR8_DIR" \
        "$pack_dir$B_AGENT_LIBS" \
        "$pack_dir$B_BIN" \
        "$pack_dir$B_SYSTEMD/${B_SERVICE}.service.d" \
        "$pack_dir$B_DRONE_ETC" \
        "$pack_dir${B_DRONE_DATA}/log"

    # CR8 firmware — the field tarball is a DEPLOYMENT PATH: same stamp gate as
    # ssh/sd-mount; the stamp ships next to the bins so the
    # artifact's provenance is provable in the field.
    if [[ -f "$CR8_ITCM" || -f "$CR8_SDRAM" ]]; then
        verify_build_type_stamp_cr8
        [[ -f "$CR8_ITCM" ]]  && cp "$CR8_ITCM"  "$pack_dir$B_CR8_DIR/"
        [[ -f "$CR8_SDRAM" ]] && cp "$CR8_SDRAM" "$pack_dir$B_CR8_DIR/"
        [[ -f "$CR8_STAMP" ]] && cp "$CR8_STAMP" "$pack_dir$B_CR8_DIR/"
    fi

    # CA55 agent
    [[ -f "$AGENT_BIN" ]] && { cp "$AGENT_BIN" "$pack_dir$B_BIN/CustomXRCEAgent"; \
                                chmod +x "$pack_dir$B_BIN/CustomXRCEAgent"; }
    [[ -f "$AGENT_START" ]] && { cp "$AGENT_START" "$pack_dir$B_BIN/xrce-agent-start"; \
                                  chmod +x "$pack_dir$B_BIN/xrce-agent-start"; }
    [[ -f "$SYSTEMD_SRC/start_active_track.sh" ]] && \
        { cp "$SYSTEMD_SRC/start_active_track.sh" "$pack_dir$B_BIN/start_active_track.sh"; \
          chmod +x "$pack_dir$B_BIN/start_active_track.sh"; }
    while IFS= read -r lib; do cp -a "$lib" "$pack_dir$B_AGENT_LIBS/"; done < <(collect_agent_libs)

    # systemd
    [[ -f "$SYSTEMD_SRC/custom_xrce_agent.service" ]] && \
        cp "$SYSTEMD_SRC/custom_xrce_agent.service" "$pack_dir$B_SYSTEMD/"
    # Mandatory drop-ins: fastdds-version (tracked single source) + fastdds-lo + cpu-affinity.
    cp "$AGENT_DROPIN" "$pack_dir$B_SYSTEMD/${B_SERVICE}.service.d/"
    [[ -f "$SYSTEMD_SRC/custom_xrce_agent.service.d/fastdds-lo.conf" ]] && \
        cp "$SYSTEMD_SRC/custom_xrce_agent.service.d/fastdds-lo.conf" \
           "$pack_dir$B_SYSTEMD/${B_SERVICE}.service.d/"
    [[ -f "$SYSTEMD_SRC/custom_xrce_agent.service.d/cpu-affinity.conf" ]] && \
        cp "$SYSTEMD_SRC/custom_xrce_agent.service.d/cpu-affinity.conf" \
           "$pack_dir$B_SYSTEMD/${B_SERVICE}.service.d/"
    for unit in active-track.service px4-follower.service px4-follower-enable.service wl-follower.service cpu-performance.service udhcpc-wlu1.service ros2-gesture.service; do
        [[ -f "$SYSTEMD_SRC/$unit" ]] && cp "$SYSTEMD_SRC/$unit" "$pack_dir$B_SYSTEMD/"
    done
    # Pack drop-in into optional/ so field installs without repo access can still
    # activate SHM mode manually.  install.sh does NOT copy it automatically.
    mkdir -p "$pack_dir/optional/systemd"
    [[ -f "$SYSTEMD_SRC/custom_xrce_agent.service.d/ros2-gesture-shm.conf" ]] && \
        cp "$SYSTEMD_SRC/custom_xrce_agent.service.d/ros2-gesture-shm.conf" \
           "$pack_dir/optional/systemd/"
    [[ -f "$SYSTEMD_SRC/px4-follower-enable.py" ]] && cp "$SYSTEMD_SRC/px4-follower-enable.py" "$pack_dir$B_BIN/"
    [[ -f "$SYSTEMD_SRC/custom_xrce_agent.env" ]] && \
        { mkdir -p "$(dirname "$pack_dir$B_ENV_FILE")"; \
          cp "$SYSTEMD_SRC/custom_xrce_agent.env" "$pack_dir$B_ENV_FILE"; }
    # FastDDS loopback profile
    [[ -f "$SYSTEMD_SRC/fastdds_lo.xml" ]] && \
        { mkdir -p "$pack_dir/home/root"; cp "$SYSTEMD_SRC/fastdds_lo.xml" "$pack_dir/home/root/fastdds_lo.xml"; }

    # ROS 2 + models (optional — large, skip if not present)
    [[ -d "$ROS_INSTALL" ]] && { mkdir -p "$pack_dir$B_ROS2"; cp -a "$ROS_INSTALL/." "$pack_dir$B_ROS2/"; }
    [[ -d "$PREBUILT/models/yolov8s_pose_wo_post" ]] && \
        { mkdir -p "$pack_dir$B_POSE_MODEL"; cp -a "$PREBUILT/models/yolov8s_pose_wo_post/." "$pack_dir$B_POSE_MODEL/"; }
    [[ -d "$PREBUILT/models/yolov8n" ]] && \
        { mkdir -p "$pack_dir$B_MODELS"; cp -a "$PREBUILT/models/yolov8n/." "$pack_dir$B_MODELS/"; }
    [[ -d "$PREBUILT/lib/aarch64" ]] && { mkdir -p "$pack_dir$B_DRPAI_LIBS"; cp -a "$PREBUILT/lib/aarch64/." "$pack_dir$B_DRPAI_LIBS/"; }

    # install.sh — runs on the board with no build env needed
    cat > "$pack_dir/install.sh" <<'INSTALL'
#!/bin/bash
# install.sh — deploy board_deploy/ to the running RZ/V2H board.
set -euo pipefail
cd "$(dirname "$0")"
BOARD_SERVICE="custom_xrce_agent"

echo "[install] Deploying RZ/V2H drone stack..."

# Stop the services BEFORE the copy: Yocto has NO rsync, so the sync below uses
# cp -a, which writes IN PLACE — overwriting a RUNNING binary (e.g. the agent at
# /usr/bin/CustomXRCEAgent) would fail with ETXTBSY. (The old rsync invocation
# only ever masked this via its tmp+rename trick — and could not run at all on a
# stock board.) Services are re-enabled/restarted at the end.
systemctl stop "$BOARD_SERVICE" 2>/dev/null || true
systemctl stop active-track.service px4-follower.service ros2-gesture.service 2>/dev/null || true

# Sync every directory into its mirror on-board path (cp -a: preserves
# perms/symlinks/times; merge semantics match the old rsync -a src/ dest/)
for d in boot home usr etc; do [ -d "$d" ] && cp -a "$d/." "/$d/"; done

# drone-data goes to p3 — verify mount
if mountpoint -q /drone-data 2>/dev/null || [ -d /drone-data ]; then
    for d in drone-data; do [ -d "$d" ] && cp -a "$d/." "/$d/"; done
else
    echo "[WARN] /drone-data not mounted — skipping drone-data files (will be seeded on first boot)"
fi

systemctl daemon-reload
systemctl enable  "$BOARD_SERVICE"
systemctl enable --now cpu-performance.service 2>/dev/null || true
systemctl enable active-track.service 2>/dev/null || true
systemctl enable px4-follower.service 2>/dev/null || true
systemctl enable px4-follower-enable.service 2>/dev/null || true
systemctl restart "$BOARD_SERVICE"
echo "[install] Done. Check: journalctl -u $BOARD_SERVICE -f"
echo ""
echo "[install] To enable gesture SHM mode (opt-in):"
echo "  mkdir -p /etc/systemd/system/custom_xrce_agent.service.d"
echo "  cp optional/systemd/ros2-gesture-shm.conf /etc/systemd/system/custom_xrce_agent.service.d/"
echo "  systemctl daemon-reload"
echo "  systemctl restart custom_xrce_agent.service   # apply RZV_SHM_REQUIRED=1 to running process"
echo "  systemctl enable --now ros2-gesture.service"
INSTALL
    chmod +x "$pack_dir/install.sh"

    tar -czf "$pack_tar" -C "$REPO" board_deploy
    rm -rf "$pack_dir"
    log_info "Tarball: $pack_tar  ($(du -h "$pack_tar" | cut -f1))"
    echo ""
    echo "  Field install:"
    echo "    scp $pack_tar root@<BOARD_IP>:/tmp/"
    echo "    ssh root@<BOARD_IP> 'cd /tmp && tar xzf board_deploy.tar.gz && bash board_deploy/install.sh'"
}

# ════════════════════════════════════════════════════════════════════════════
#  Main dispatch
# ════════════════════════════════════════════════════════════════════════════
echo ""
echo -e "${BOLD}=== RZ/V2H prepare_board  command=${COMMAND}  $(
    [[ -n "$SDCARD" ]] && echo "sdcard=${SDCARD}" || echo "host=${TARGET_ID}"
) ===${NC}"
$DRY_RUN && echo "(dry-run — no changes)"
echo ""

if [[ -n "$SDCARD" ]]; then
    # ── SD card mode ──────────────────────────────────────────────────────
    case "$COMMAND" in
        check)     check_sdcard_partitions ;;
        partition) partition_sdcard ;;
        cr8)       with_sdcard_mounts deploy_cr8_mount ;;
        ca55)      with_sdcard_mounts deploy_ca55_mount ;;
        ros2)      with_sdcard_mounts deploy_ros2_mount ;;
        all)
            partition_sdcard  # create p3 if missing; exits if p3 already exists (idempotent)
            with_sdcard_mounts deploy_all_to_mounts
            ;;
        *) die "Unknown command: $COMMAND" ;;
    esac
else
    # ── SSH mode ──────────────────────────────────────────────────────────
    case "$COMMAND" in
        check) cmd_check ;;
        partition)
            log_warn "'partition' only applies in --sdcard mode. For SSH use:"
            echo "  ssh ${TARGET_ID} fdisk -l /dev/mmcblk0"
            ;;
        cr8)
            deploy_cr8_ssh
            seed_drone_data_ssh
            log_info "Reboot or power-cycle CR8 to load new firmware."
            ;;
        ca55)  deploy_ca55_ssh ;;
        ros2)  deploy_ros2_ssh ;;
        all)
            deploy_cr8_ssh
            seed_drone_data_ssh
            deploy_ca55_ssh
            deploy_ros2_ssh
            echo ""
            log_info "Full deploy complete.  Reboot the board to activate CR8 firmware."
            echo "  Logs:  ssh ${TARGET_ID} journalctl -u ${B_SERVICE} -f"
            echo "  RTT:   SEGGER RTT for CR8 diagnostics (see docs/debugging.md)"
            ;;
        *) die "Unknown command: $COMMAND" ;;
    esac
fi

$DO_PACK && build_pack

echo ""
log_info "Done."
