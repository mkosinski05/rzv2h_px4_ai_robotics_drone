#!/bin/bash
# start_active_track.sh — bring up the three inference nodes (detection_bridge,
# tracker, selector). Invoked by active-track.service. CPU affinity (CPU 2) is
# inherited from the systemd unit's CPUAffinity= directive.
#
# Note: source MUST run before any '&' background spawn — otherwise the
# LD_LIBRARY_PATH set by setup.bash propagates only to the backgrounded chain,
# and subsequent foreground spawns lose ROS 2 env.
#
# Don't use `set -u`: ROS 2's setup.bash references unset vars (AMENT_TRACE_*).

export HOME=/home/root
export ROS_LOG_DIR=/home/root/.ros/log

source /opt/ros/jazzy/setup.bash
source /home/root/ros2_ws/install/setup.bash

ROS2_WS=/home/root/ros2_ws/install
# 7c: bringup folded into rzv2h_bringup_drone (was active_track_bringup). The platform
# package installs config/ to share/rzv2h_bringup_drone/ — service would start but die at
# runtime if this still pointed at the retired active_track_bringup share path.
PARAMS="$ROS2_WS/share/rzv2h_bringup_drone/config/active_track.yaml"

# All five processes are started as background children, their PIDs are
# tracked individually, and `wait -n` blocks until the first one exits —
# whatever the status. We always exit non-zero so systemd's Restart=on-failure
# brings the unit back up; without the force-to-1 a clean child exit (e.g.
# qgc_track_bridge SIGTERM'd by something) would silently stop the unit.
# Previously rec_trigger ran in the foreground (exec), which hid crashes of
# qgc_track_bridge / selector / tracker behind a healthy-looking unit.
pids=()
cleanup() {
    trap - EXIT INT TERM   # disarm to prevent re-entry
    for pid in "${pids[@]}"; do
        kill -TERM "$pid" 2>/dev/null
    done
    # Wait up to ~2 s for children to exit cleanly, then SIGKILL stragglers.
    for _ in 1 2 3 4; do
        local any_alive=0
        for pid in "${pids[@]}"; do
            if kill -0 "$pid" 2>/dev/null; then
                any_alive=1
                break
            fi
        done
        [ "$any_alive" -eq 0 ] && return
        sleep 0.5
    done
    for pid in "${pids[@]}"; do
        kill -KILL "$pid" 2>/dev/null
    done
}
trap cleanup EXIT INT TERM

"$ROS2_WS/lib/active_track_detector/detection_bridge_node" --ros-args --params-file "$PARAMS" &
pids+=($!)
sleep 1
"$ROS2_WS/lib/active_track_tracker/tracker_node" --ros-args --params-file "$PARAMS" &
pids+=($!)
sleep 1
"$ROS2_WS/lib/active_track_selector/selector_node" --ros-args --params-file "$PARAMS" &
pids+=($!)
sleep 1
# QGC clickable LOCK bridge — peer to QGC on UDP 14560 (separate from
# SiK MAVLink which still goes UART5 → SiK → QGC).
"$ROS2_WS/lib/qgc_track_bridge/qgc_track_bridge" &
pids+=($!)
sleep 1
# Arm-gated recording trigger — watches /fmu/out/vehicle_status and pings
# the CustomXRCEAgent (UDP 127.0.0.1:50030) so MP4 recording follows the
# arming_state edges. No-op if QGC_RECORD_DIR is unset in the agent env.
"$ROS2_WS/lib/qgc_track_bridge/rec_trigger" &
pids+=($!)

# Block until any one child exits. Force non-zero status so Restart=on-failure
# fires unconditionally — a clean exit from any one of the five processes is
# still a fault from the unit's perspective.
wait -n
status=$?
[ "$status" -eq 0 ] && status=1
echo "active-track: child exited (status=$status) — bringing service down for restart" >&2
exit "$status"
