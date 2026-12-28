#!/usr/bin/env bash
# Runs the hand classifier and the user's PX4 controller as one supervised unit.
# Do not use `set -u`: ROS setup.bash references unset AMENT_TRACE_* variables.
set -eo pipefail

export HOME=/home/root
export ROS_LOG_DIR=/home/root/.ros/log
unset LD_LIBRARY_PATH
source /opt/ros/jazzy/setup.bash
source /home/root/ros2_ws/install/setup.bash
export LD_LIBRARY_PATH="/opt/ros/jazzy/lib:/home/root/ros2_ws/install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export ROS_DOMAIN_ID=0
export FASTDDS_DEFAULT_PROFILES_FILE=/home/root/fastdds_lo.xml

send_agent_config() {
    python3 - "$1" <<'PY'
import socket
import sys

message = sys.argv[1].encode("utf-8")
with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
    sock.sendto(message, ("127.0.0.1", 50020))
PY
}

# The Agent skips all inference in normal mode. active_track + hand view selects
# the hand model; this service deliberately does not start the person tracker,
# QGC bridge, or any other Offboard publisher.
send_agent_config '{"demo_mode":"active_track","view_mode":"hand","conf_min":0.15,"draw_skeleton":true}'

pids=()
cleanup() {
    trap - EXIT INT TERM
    for pid in "${pids[@]}"; do
        kill -INT "$pid" 2>/dev/null || true
    done
    for pid in "${pids[@]}"; do
        wait "$pid" 2>/dev/null || true
    done
    send_agent_config '{"demo_mode":"normal","view_mode":"person"}' || true
}
trap cleanup EXIT
trap 'exit 0' INT TERM

ros2 launch gesture_classifier gesture_classifier.launch.py pose_source:=shm &
pids+=("$!")
# Give the classifier time to attach to the Agent's SHM queues before its
# consumer starts. If the launch process exits during this window, fail below.
sleep 3
if ! kill -0 "${pids[0]}" 2>/dev/null; then
    echo "hand-gesture: classifier exited during startup" >&2
    exit 1
fi

case "${HAND_GESTURE_ARM:-0}" in
    0) controller_args=(main --live) ;;
    1) controller_args=(main --live --gesture-arm) ;;
    *)
        echo "hand-gesture: HAND_GESTURE_ARM must be 0 or 1" >&2
        exit 2
        ;;
esac

python3 /home/root/hand_attitude/hand_gesture_px4_controller.py "${controller_args[@]}" &
pids+=("$!")

# A child exiting means the pipeline is incomplete. Clean up its peer and let
# systemd restart the full pipeline rather than leave a partial service active.
set +e
wait -n
status=$?
set -e
echo "hand-gesture: child exited (status=$status); restarting complete pipeline" >&2
exit 1
