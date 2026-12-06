#!/bin/bash
# demo_wakeup_probe_run.sh — deploy + run the OFFBOARD wake-up de-risk probe on the drone board.
# Measure OFFBOARD signal-clear latency on target.
#
# Usage (from HOST, board reachable):
#   ./demo_wakeup_probe_run.sh measure          # SAFE: disarmed, stream only, measure signal-clear latency
#   ./demo_wakeup_probe_run.sh offboard         # ALSO send DO_SET_MODE->OFFBOARD (props-off, RC-arm in hand)
#   BOARD=192.168.0.141 ./demo_wakeup_probe_run.sh measure
#
# SAFETY:
#   * 'measure' never arms, never changes mode, never commands thrust (q=level, thrust=0).
#     With the vehicle DISARMED it is pure measurement. RUN THIS FIRST.
#   * 'offboard' additionally requests OFFBOARD to time the switch — props OFF, RC kill in hand only.
#   * The probe NEVER arms in either mode (RC ARM stays the operator's physical gate, per the plan).
set -u
BOARD="${BOARD:-192.168.0.141}"
MODE="${1:-measure}"
DUR="${DUR:-30}"
SRC="$(cd "$(dirname "$0")" && pwd)/demo_wakeup_probe.py"
REMOTE=/home/root/demo_wakeup_probe.py

case "$MODE" in
  measure)  ARGS="--duration $DUR" ;;
  offboard) ARGS="--send-offboard --settle 1.0 --duration $DUR" ;;
  *) echo "usage: $0 {measure|offboard}"; exit 2 ;;
esac

echo "=== deploy probe -> $BOARD:$REMOTE ==="
scp -o ConnectTimeout=8 "$SRC" "root@$BOARD:$REMOTE" || { echo "scp failed (board reachable?)"; exit 1; }

echo "=== run probe (mode=$MODE, ${DUR}s) ==="
echo "    watch for: '>>> offboard signal CLEARED at t+<X>s' = the wake-up latency"
ssh -o ConnectTimeout=8 "root@$BOARD" bash -s <<EOF
export RCUTILS_LOGGING_BUFFERED_STREAM=0 RCUTILS_COLORIZED_OUTPUT=0
set +u
source /opt/ros/jazzy/setup.bash
source /home/root/ros2_ws/install/setup.bash 2>/dev/null
timeout $((DUR + 8)) python3 $REMOTE $ARGS 2>&1
EOF
echo "=== done ==="
