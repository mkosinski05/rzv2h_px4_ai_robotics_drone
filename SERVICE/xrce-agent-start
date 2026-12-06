#!/bin/bash
# xrce_agent_start.sh — probe QGC_IP_CANDIDATES, start agent with live IPs only.
#
# Reads environment set by /etc/default/custom_xrce_agent (loaded via EnvironmentFile=
# in custom_xrce_agent.service).  Probes all candidate IPs in parallel so startup
# delay equals one probe timeout regardless of how many candidates are listed.
#
# Env vars consumed:
#   QGC_IP_CANDIDATES         comma-separated candidate IPs to probe  (e.g. "192.168.1.188,192.168.1.126")
#   QGC_PROBE_TIMEOUT_S       seconds to wait per ping probe          (default: 2)
#   QGC_PROBE_RETRY_TIMEOUT_S max seconds to retry probe sweep if all offline (default: 30)
#                             — handles cold-boot race where WiFi associates after this service starts
#   QGC_IP                    legacy fallback when CANDIDATES not set (passed through as-is)
#   XRCE_VERBOSITY            agent -v level: 0=off 1=error 4=info 6=debug (default: 1)
#   XRCE_COMM_CORE            agent -c core index for RPC comm         (default: 3)
#   AI_CAMERA                 V4L2 device path
#   AI_MODEL                  Primary model dir (YOLOv8s-pose, default)
#   AI_MODEL_FALLBACK         Fallback model dir (YOLOv8n detect) used if AI_MODEL missing

set -euo pipefail

CANDIDATES="${QGC_IP_CANDIDATES:-}"
TIMEOUT="${QGC_PROBE_TIMEOUT_S:-2}"
RETRY_TIMEOUT_S="${QGC_PROBE_RETRY_TIMEOUT_S:-30}"
RETRY_INTERVAL_S=5
PROBE_ENABLED="${QGC_PROBE_ENABLED:-0}"
VERBOSITY="${XRCE_VERBOSITY:-1}"
COMM_CORE="${XRCE_COMM_CORE:-2}"

log() { echo "[xrce-agent-start] $*" >&2; }

# ── IP probing ──────────────────────────────────────────────────────────────
# Populates global `live_ips` array. Uses parallel ping so total wall-clock =
# QGC_PROBE_TIMEOUT_S regardless of candidate count.
# Disabled by default (QGC_PROBE_ENABLED=0): GStreamer's multiudpsink fans
# out to all destinations and offline IPs are silently dropped at the kernel,
# so probing is cosmetic — the only cost is the wall-clock probe delay (~2 s
# when any candidate is unreachable). Set QGC_PROBE_ENABLED=1 to re-enable
# probe + retry-loop (useful for diagnostics).

probe_candidates() {
    live_ips=()

    if [[ -z "$CANDIDATES" ]]; then
        # Legacy mode: QGC_IP_CANDIDATES not defined — use QGC_IP as-is.
        if [[ -n "${QGC_IP:-}" ]]; then
            live_ips+=("$QGC_IP")
            log "QGC_IP_CANDIDATES not set; using QGC_IP=${QGC_IP} without probing"
        fi
        return
    fi

    local tmpdir; tmpdir=$(mktemp -d)
    local seen=() raw=() ip tok dup s
    IFS=',' read -ra tokens <<< "$CANDIDATES"
    for tok in "${tokens[@]}"; do
        ip="${tok//[[:space:]]/}"
        [[ -z "$ip" ]] && continue
        dup=0
        for s in "${seen[@]+"${seen[@]}"}"; do [[ "$s" == "$ip" ]] && dup=1 && break; done
        (( dup )) && continue
        seen+=("$ip")
        raw+=("$ip")
    done

    declare -A pid_of=()
    for ip in "${raw[@]}"; do
        ( ping -c 1 -W "$TIMEOUT" "$ip" &>/dev/null \
            && echo ok > "$tmpdir/$ip" \
            || echo fail > "$tmpdir/$ip" ) &
        pid_of["$ip"]=$!
    done

    for ip in "${raw[@]}"; do
        wait "${pid_of[$ip]}" 2>/dev/null || true
        result=$(cat "$tmpdir/$ip" 2>/dev/null || echo fail)
        if [[ "$result" == ok ]]; then
            live_ips+=("$ip")
            log "QGC $ip → online"
        else
            log "QGC $ip → offline, skipped"
        fi
    done

    rm -rf "$tmpdir"
}

# Decide candidate list — probe-and-filter (opt-in) or pass-through (default).

live_csv=""

if [[ "$PROBE_ENABLED" == "1" ]]; then
    # Initial probe; if everything offline (cold-boot WiFi association race), retry
    # every RETRY_INTERVAL_S up to RETRY_TIMEOUT_S before falling back to no stream.
    elapsed=0
    probe_candidates
    while [[ ${#live_ips[@]} -eq 0 && $elapsed -lt $RETRY_TIMEOUT_S && -n "$CANDIDATES" ]]; do
        log "all QGC candidates offline; retrying in ${RETRY_INTERVAL_S}s (waited ${elapsed}s of ${RETRY_TIMEOUT_S}s)"
        sleep "$RETRY_INTERVAL_S"
        elapsed=$((elapsed + RETRY_INTERVAL_S))
        probe_candidates
    done

    if [[ ${#live_ips[@]} -eq 0 ]]; then
        log "WARNING: no reachable QGC hosts — video stream disabled"
    fi

    for ip in "${live_ips[@]+"${live_ips[@]}"}"; do
        live_csv="${live_csv:+$live_csv,}$ip"
    done
else
    # Probe disabled (faster boot). Pass all candidates straight through:
    # multiudpsink fans UDP to each, kernel drops sends to unreachable IPs.
    if [[ -n "$CANDIDATES" ]]; then
        # strip whitespace, dedupe; preserve order
        live_csv=$(echo "$CANDIDATES" | tr -d '[:space:]' \
                   | awk -F, '{ for (i=1;i<=NF;i++) if (!seen[$i]++) printf "%s%s", (out++?",":""), $i }')
        log "probe disabled — streaming to all candidates: $live_csv"
    elif [[ -n "${QGC_IP:-}" ]]; then
        live_csv="$QGC_IP"
        log "probe disabled — using QGC_IP=$QGC_IP"
    fi
fi

# ── WiFi gateway override ───────────────────────────────────────────────────
# When the WiFi gateway is itself a QGC candidate (i.e. PC is in AP/hotspot
# mode at 10.42.0.1), stream only to that gateway to avoid fanning out.
# When the gateway is a regular router (not in CANDIDATES) — e.g. "harry"
# network where gateway=192.168.1.1 but QGC is at 192.168.1.127 — keep
# live_csv as-is so the stream still reaches the actual QGC machine.
#
# QGC_WIFI_WAIT_S: max seconds to wait for wlu1 default route at boot.
# The service starts before WiFi associates; without this wait the gateway
# check always sees an empty route and falls back to all CANDIDATES.
# Set to 0 in /etc/default/custom_xrce_agent to disable (no boot delay).
QGC_WIFI_WAIT_S="${QGC_WIFI_WAIT_S:-10}"

_wifi_gw=""
if ip link show wlu1 &>/dev/null && [[ "${QGC_WIFI_WAIT_S}" -gt 0 ]]; then
    _wlu1_waited=0
    while [[ $_wlu1_waited -lt "$QGC_WIFI_WAIT_S" ]]; do
        _wifi_gw=$(ip route show dev wlu1 default 2>/dev/null | awk 'NR==1{print $3}')
        [[ -n "$_wifi_gw" ]] && break
        sleep 1
        _wlu1_waited=$(( _wlu1_waited + 1 ))
    done
    if [[ -z "$_wifi_gw" ]]; then
        log "WiFi gateway not available after ${_wlu1_waited}s — using all candidates"
    fi
else
    _wifi_gw=$(ip route show dev wlu1 default 2>/dev/null | awk 'NR==1{print $3}')
fi
if [[ -n "$_wifi_gw" ]] && \
   echo "${CANDIDATES:-}" | tr ',' '\n' | grep -qxF "$_wifi_gw"; then
    live_csv="$_wifi_gw"
    log "WiFi gateway $_wifi_gw is a QGC candidate (AP mode) — streaming only to AP"
elif [[ -n "$_wifi_gw" ]]; then
    log "WiFi gateway $_wifi_gw is not a QGC candidate (regular router) — keeping: ${live_csv:-none}"
fi

# ── Model selection: pose (default) → detect (fallback) ────────────────────
# Returns 0 if the directory contains a loadable model file.
_model_ok() { local d="$1"; [[ -n "$d" ]] && { [[ -f "$d/mera.plan" ]] || [[ -f "$d/deploy.json" ]]; }; }

selected_model="${AI_MODEL:-}"
if ! _model_ok "$selected_model"; then
    _fb="${AI_MODEL_FALLBACK:-}"
    if _model_ok "$_fb"; then
        log "AI_MODEL=${selected_model:-<unset>} missing model files — using fallback: $_fb (detect-only; gesture outputs NONE)"
        selected_model="$_fb"
    else
        log "WARNING: AI_MODEL and AI_MODEL_FALLBACK both unusable — starting without AI model"
        selected_model=""
    fi
else
    log "AI model: $selected_model"
fi

# ── Build argument list ─────────────────────────────────────────────────────

args=(-c "$COMM_CORE" -v "$VERBOSITY")
[[ -n "$live_csv" ]]        && args+=(--qgc-ip    "$live_csv")
[[ -n "${AI_CAMERA:-}" ]]   && args+=(--ai-camera "$AI_CAMERA")
[[ -n "$selected_model" ]]  && args+=(--ai-model  "$selected_model")

log "Starting CustomXRCEAgent ${args[*]}"
exec /usr/bin/CustomXRCEAgent "${args[@]}"
