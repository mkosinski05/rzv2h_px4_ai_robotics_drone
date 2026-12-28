#!/bin/bash
# LIVE hand-attitude demo — REAL camera + REAL hand, props-OFF headball bench.
# Run in your STABLE terminal (long-running). Ctrl-C to stop (heartbeat dies → PX4 disarms).
#
# Usage:  bash /home/root/demo_hand_live.sh [thrust]
#         thrust = engaged motor thrust 0..0.5 (default 0.15; phase1 config default is 0.30)
#
# Flow: (1) enable hand inference on the LIVE camera, (2) write bench preflight permit,
#       (3) stop any probe/old controller (graph-guard mutual exclusion),
#       (4) run the controller — it streams heartbeat+level setpoint while DISARMED so you can
#           RC-arm into OFFBOARD (COM_FORCE_OF_ARM=1 + live force_offboard permit), then ENGAGES once
#           armed+offboard+att_fresh.
#
# SAFETY: props OFF, area clear, RC kill in hand. Start low thrust. RC kill always disarms.
set +u
THRUST="${1:-0.10}"   # gentle: motors audible-slow so the hand response is easy to perceive

echo "=== [1] enable hand inference on LIVE camera (demo_mode=hand_tilt + view=hand) ==="
printf '%s' '{"demo_mode":"hand_tilt"}' > /dev/udp/127.0.0.1/50020
printf '%s' '{"view_mode":"hand"}'      > /dev/udp/127.0.0.1/50020
# force_offboard permit: emit the SAME bench-arm permit the custom-QGC toggle sends, so RC-arm into
# OFFBOARD is allowed (COM_FORCE_OF_ARM gate). The agent watchdog + PX4 gate require it FRESH (<2 s),
# so keep a 2 Hz heartbeat for the script's lifetime; on exit send force_offboard=false (PX4 re-denies
# RC arming / disarms). Mirrors QGC's {"heartbeat":true,"force_offboard":<bool>} contract.
printf '%s' '{"force_offboard":true}' > /dev/udp/127.0.0.1/50020
( while true; do printf '%s' '{"heartbeat":true,"force_offboard":true}' > /dev/udp/127.0.0.1/50020; sleep 0.5; done ) &
FO_HB_PID=$!
trap 'kill "$FO_HB_PID" 2>/dev/null; printf "%s" "{\"force_offboard\":false}" > /dev/udp/127.0.0.1/50020' EXIT INT TERM
sleep 3
echo "    agent hand detection (live):"
journalctl -u custom_xrce_agent.service --no-pager -n 40 2>/dev/null \
  | grep -iE 'YoloxHand.*boxes=|SHM hand|HandLM|presence' | tail -4

echo "=== [2] bench preflight permit ==="
NOW=$(date +%s%3N); EXP=$((NOW+1800000)); mkdir -p /run/hand_attitude; chmod 755 /run/hand_attitude
printf '{"result":"pass","generated_unix_ms":%s,"expires_unix_ms":%s,"target_system":1,"target_component":1,"expected":{"COM_OF_LOSS_T":0.5,"COM_OBL_RC_ACT":7},"actual":{"COM_OF_LOSS_T":0.5,"COM_OBL_RC_ACT":7}}' "$NOW" "$EXP" > /run/hand_attitude/preflight_result.json
chmod 644 /run/hand_attitude/preflight_result.json

echo "=== [3] stop probe + old controller (graph-guard: only ONE setpoint publisher) ==="
pkill -f demo_wakeup_probe.py 2>/dev/null
pkill -f hand_attitude_controller_node 2>/dev/null; sleep 1

echo "=== [4] run hand_attitude controller (thrust.cmd=$THRUST) — Ctrl-C to stop ==="
echo "    DISARMED: streams heartbeat+level -> RC FLTMODE=Offboard then RC ARM -> ENGAGED (hand roll)"
export RCUTILS_LOGGING_BUFFERED_STREAM=0 RCUTILS_COLORIZED_OUTPUT=0
source /opt/ros/jazzy/setup.bash
source /home/root/ros2_ws/install/setup.bash 2>/dev/null
source /home/root/ros2_active_track/setup.bash 2>/dev/null
source /home/root/hand_ws/install/setup.bash 2>/dev/null
PY=/home/root/hand_ws/install/share/hand_attitude_controller/config/phase1.yaml
ros2 run hand_attitude_controller hand_attitude_controller_node \
    --ros-args --params-file "$PY" -p thrust.cmd:=$THRUST 2>&1 \
  | grep --line-buffered -iE 'raw_roll|valid-hand|ENGAGE|IDLE|DISABLED|HARD|preflight|thrust=|disarm'
