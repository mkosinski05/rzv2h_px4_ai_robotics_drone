#!/usr/bin/env bash
# deploy_ca55.sh — deploy the (already-built) CA55 CustomXRCEAgent + canonical libs + systemd drop-in +
# start wrapper to the drone board. 7c cutover: the BUILD now lives in the platform (tools/build_app.sh
# agent -> platform build.sh -> ca55/agent/scripts/build_agent_core.sh, output under
# board/ca55/agent/build_platform). This script owns only the product-side DEPLOY half — the hardened
# atomic lib swap + /proc/maps canonical-lib assertion extracted verbatim from the retired
# ca55_stack/xrce_dds_agent/build_platform_agent.sh do_deploy (so deleting ca55_stack loses nothing).
#
# Usage:
#   tools/build_app.sh agent                                   # build first (platform core)
#   ALLOW_BOARD_DEPLOY=true RZV_TARGET_HOST=192.168.0.141 board/ca55/deploy_ca55.sh
#
# Gated: refuses to mutate the board without ALLOW_BOARD_DEPLOY=true. NO reboot/arm/props. Rollback hint
# is printed by the on-board apply step on failure (libdir.prev + CustomXRCEAgent.preStep3).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"            # board/ca55
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
POKY_ENV="${POKY_ENVIRONMENT_SETUP:-/opt/toolchains/poky/3.1.31/environment-setup-aarch64-poky-linux}"
AGENT_DIR="$SCRIPT_DIR/agent"                                        # board/ca55/agent
BUILD_DIR="${BUILD_DIR:-$AGENT_DIR/build_platform}"
MICRO_XRCE_BUILD_DIR="${MICRO_XRCE_BUILD_DIR:-$AGENT_DIR/build_micro_xrce_canonical}"
BIN="${BIN:-$BUILD_DIR/CustomXRCEAgent}"

log(){ echo "[deploy-ca55] $*"; }
die(){ echo "[deploy-ca55] ERROR: $*" >&2; exit 1; }

# Resolve canonical FastDDS/FastCDR lib dirs from the SuperBuild temp_install. Sets FDDS_LIB/FCDR_LIB.
_resolve_lib_dirs() {
  local fdds fcdr
  fdds="$(find "$MICRO_XRCE_BUILD_DIR/temp_install" -name 'libfastdds.so' 2>/dev/null | head -1)"
  fcdr="$(find "$MICRO_XRCE_BUILD_DIR/temp_install" -name 'libfastcdr.so' 2>/dev/null | head -1)"
  [ -f "$fdds" ] || die "FastDDS (libfastdds.so) not under $MICRO_XRCE_BUILD_DIR/temp_install — run 'tools/build_app.sh agent' first"
  [ -f "$fcdr" ] || die "FastCDR (libfastcdr.so) not under $MICRO_XRCE_BUILD_DIR/temp_install — run 'tools/build_app.sh agent' first"
  FDDS_LIB="$(dirname "$fdds")"
  FCDR_LIB="$(dirname "$fcdr")"
}

# Stage the canonical agent lib set (flat, symlink-chain preserved) into $1. Hard-fails if any of the
# 5 required libs is missing or basenames collide. The ONE source of the deploy lib set.
_stage_libs() {
  local dest="$1"; [ -n "$dest" ] || die "_stage_libs: DESTDIR required"
  [ -n "${SDKTARGETSYSROOT:-}" ] || die "_stage_libs: SDKTARGETSYSROOT unset — source the Poky env first"
  _resolve_lib_dirs
  shopt -s nullglob
  local libs=(
    "$MICRO_XRCE_BUILD_DIR"/libmicroxrcedds_agent.so*
    "$FDDS_LIB"/libfastdds.so*
    "$FCDR_LIB"/libfastcdr.so*
    "$SDKTARGETSYSROOT"/usr/lib64/libssl.so.1.1
    "$SDKTARGETSYSROOT"/usr/lib64/libcrypto.so.1.1
  )
  shopt -u nullglob
  local need
  for need in libmicroxrcedds_agent.so libfastdds.so libfastcdr.so libssl.so.1.1 libcrypto.so.1.1; do
    printf '%s\n' "${libs[@]##*/}" | grep -q "^${need}" \
      || die "_stage_libs: required lib missing from set: $need (build the SuperBuild first)"
  done
  local dups; dups="$(printf '%s\n' "${libs[@]##*/}" | sort | uniq -d)"
  [ -z "$dups" ] || die "_stage_libs: duplicate lib basenames (collision risk): $dups"
  mkdir -p "$dest"
  cp -a "${libs[@]}" "$dest/"      # cp -a preserves the .so→.so.3→.so.3.6.1.0 chain
  log "staged $(ls "$dest" | wc -l) libs (flat) → $dest"
}

# Stage libs into a dir (for prepare_board.sh SD-mount / --pack). Sources Poky itself.
do_stage() {
  local dest="$1"; [ -n "$dest" ] || die "usage: $0 stage <DESTDIR>"
  unset LD_LIBRARY_PATH
  # shellcheck disable=SC1090
  source "$POKY_ENV" >/dev/null 2>&1 || die "failed to source Poky env: $POKY_ENV"
  _stage_libs "$dest"
}

# Deterministic deploy-deps from the EXACT resolved dirs. Symlink-chain-preserving (cp -a + plain tar).
# Atomic-ish lib-dir swap with a .prev rollback + on-board /proc/maps canonical-lib assertion.
do_deploy() {
  [ "${ALLOW_BOARD_DEPLOY:-}" = "true" ] \
    || die "board deploy is gated: re-run with ALLOW_BOARD_DEPLOY=true. NO reboot/arm/props."
  [ -f "$BIN" ] || die "agent binary not built: $BIN — run 'tools/build_app.sh agent' first"
  unset LD_LIBRARY_PATH
  # shellcheck disable=SC1090
  source "$POKY_ENV" >/dev/null 2>&1 || die "failed to source Poky env: $POKY_ENV"

  local host="${RZV_TARGET_HOST:-192.168.0.141}"   # drone board; never the stale 192.168.1.100
  local user="${RZV_TARGET_USER:-root}"
  local bindir="${RZV_TARGET_BIN_DIR:-/usr/bin}"
  local libdir="${RZV_TARGET_LIB_DIR:-/home/root/agent_libs}"
  local svc="${RZV_AGENT_SERVICE_NAME:-custom_xrce_agent}"
  local ssh_opts="${RZV_SSH_OPTIONS:--o StrictHostKeyChecking=no}"
  local tgt="${user}@${host}"
  log "deploy target: $tgt  (libdir=$libdir, svc=$svc)"

  # The tracked drop-in hardcodes LD_LIBRARY_PATH=/home/root/agent_libs (intentionally NOT
  # parameterized) — refuse any other target lib dir so libs + the drop-in can never disagree.
  [ "$libdir" = "/home/root/agent_libs" ] \
    || die "RZV_TARGET_LIB_DIR='$libdir' but the tracked fastdds-version.conf hardcodes /home/root/agent_libs — they must match"

  local DROPIN_SRC="$SCRIPT_DIR/systemd/custom_xrce_agent.service.d/fastdds-version.conf"
  local START_SRC="$SCRIPT_DIR/systemd/xrce_agent_start.sh"
  [ -f "$DROPIN_SRC" ] || die "tracked drop-in missing: $DROPIN_SRC"
  [ -f "$START_SRC" ]  || die "xrce-agent-start source missing: $START_SRC"

  # Stage the canonical lib set (single source: _stage_libs) → tar (symlinks preserved).
  local STAGE TARBALL; STAGE="$(mktemp -d)"; TARBALL="$(mktemp --suffix=.tgz)"
  trap 'rm -rf "$STAGE" "$TARBALL"' RETURN
  _stage_libs "$STAGE"
  tar -C "$STAGE" -czf "$TARBALL" .                 # no -h (keep symlinks); tarball outside STAGE
  # Exact versioned SONAMEs (resolved real files, as in /proc/<pid>/maps) — for the on-board
  # canonical-lib assertion so a system-lib leak fails closed instead of printing OK.
  local sn_fcdr sn_fdds sn_micro
  sn_fcdr="$(find "$STAGE" -maxdepth 1 -type f -name 'libfastcdr.so.*'             -printf '%f\n' | head -1)"
  sn_fdds="$(find "$STAGE" -maxdepth 1 -type f -name 'libfastdds.so.*'             -printf '%f\n' | head -1)"
  sn_micro="$(find "$STAGE" -maxdepth 1 -type f -name 'libmicroxrcedds_agent.so.*' -printf '%f\n' | head -1)"
  [ -n "$sn_fcdr" ] && [ -n "$sn_fdds" ] && [ -n "$sn_micro" ] \
    || die "could not resolve staged SONAMEs for the /proc/maps check (fcdr='$sn_fcdr' fdds='$sn_fdds' micro='$sn_micro')"

  # Push payload + binary + tracked drop-in + start-wrapper, then apply on board
  # (stop → swap libdir with .prev backup → install binary/drop-in/wrapper → start → verify).
  scp $ssh_opts "$TARBALL" "$tgt:/tmp/agent_libs.tgz"          || die "scp libs failed"
  scp $ssh_opts "$BIN" "$tgt:${bindir}/CustomXRCEAgent.new"    || die "scp binary failed"
  scp $ssh_opts "$DROPIN_SRC" "$tgt:/tmp/fastdds-version.conf" || die "scp drop-in failed"
  scp $ssh_opts "$START_SRC" "$tgt:/tmp/xrce-agent-start"      || die "scp xrce-agent-start failed"
  # shellcheck disable=SC2029
  ssh $ssh_opts "$tgt" "set -e
    rm -rf /tmp/agent_libs.new && mkdir -p /tmp/agent_libs.new
    tar -C /tmp/agent_libs.new -xzf /tmp/agent_libs.tgz
    systemctl stop '${svc}' 2>/dev/null || pkill -f CustomXRCEAgent 2>/dev/null || true
    rm -rf '${libdir}.prev'
    if [ -d '${libdir}' ]; then mv '${libdir}' '${libdir}.prev'; fi
    mv /tmp/agent_libs.new '${libdir}'
    if [ ! -f '${bindir}/CustomXRCEAgent.preStep3' ] && [ -f '${bindir}/CustomXRCEAgent' ]; then cp -a '${bindir}/CustomXRCEAgent' '${bindir}/CustomXRCEAgent.preStep3'; fi
    mv '${bindir}/CustomXRCEAgent.new' '${bindir}/CustomXRCEAgent'
    mv /tmp/xrce-agent-start '${bindir}/xrce-agent-start' && chmod +x '${bindir}/xrce-agent-start'
    mkdir -p /etc/systemd/system/${svc}.service.d
    cp /tmp/fastdds-version.conf /etc/systemd/system/${svc}.service.d/fastdds-version.conf
    systemctl daemon-reload
    systemctl start '${svc}'
    sleep 6
    _pid=\$(pidof CustomXRCEAgent) || { echo 'ERROR: agent not running after start (loader/binary/drop-in failure)'; journalctl -u '${svc}' --no-pager -n 25 2>/dev/null; exit 1; }
    _maps=/proc/\$_pid/maps
    for _l in '${sn_fcdr}' '${sn_fdds}' '${sn_micro}'; do
      grep -q \"${libdir}/\$_l\" \"\$_maps\" || { echo \"ERROR: \$_l NOT loaded from ${libdir} — a system lib leaked into the agent\"; grep -E 'libfast|libmicroxrce' \"\$_maps\" 2>/dev/null || true; systemctl cat '${svc}' 2>/dev/null | tail -15; journalctl -u '${svc}' --no-pager -n 25 2>/dev/null; exit 1; }
    done
    echo \"OK: agent (pid \$_pid) loads canonical libs from ${libdir} (${sn_fcdr}, ${sn_fdds}, ${sn_micro})\"
    rm -f /tmp/agent_libs.tgz /tmp/fastdds-version.conf" \
    || die "board apply failed — agent not running OR not loading canonical libs from ${libdir}. Rollback on $tgt: 'systemctl stop ${svc}; rm -rf ${libdir}; mv ${libdir}.prev ${libdir}; cp -a ${bindir}/CustomXRCEAgent.preStep3 ${bindir}/CustomXRCEAgent; rm -f /etc/systemd/system/${svc}.service.d/fastdds-version.conf; systemctl daemon-reload; systemctl start ${svc}'"
  log "deploy OK (agent running, canonical libs verified from ${libdir}) → $tgt:${bindir}/CustomXRCEAgent"
}

CMD="${1:-deploy}"
case "$CMD" in
  deploy) do_deploy ;;
  stage)  do_stage "${2:-}" ;;
  *)      die "usage: $0 [deploy|stage <DESTDIR>]" ;;
esac
