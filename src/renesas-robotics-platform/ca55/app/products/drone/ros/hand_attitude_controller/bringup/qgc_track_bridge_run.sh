#!/bin/bash
# qgc_track_bridge launcher for the hand-attitude demo (board /home/root/qgc_track_bridge_run.sh).
#
# The hand-tilt demo needs the qgc_track_bridge running to translate the agent's DMOD broadcast
# (UDP 50015) into the ROS2 permits the controller consumes — specifically /hand_attitude/force_offboard
# (the bench-arm safety permit) and /hand_attitude/engage_permit. In the active-track demo the same
# bridge is launched by start_active_track.sh alongside the tracker nodes; here it runs standalone
# (the active-track service is mutually exclusive with the hand demo, so there is no 50015 contention).
# Standalone is fine: the DMOD→permit republish path does not depend on the active-track nodes (its
# /active_track/set_target client simply has no server, which is harmless).
set +u
export HOME=/home/root
export ROS_LOG_DIR=/home/root/.ros/log
source /opt/ros/jazzy/setup.bash
source /home/root/ros2_ws/install/setup.bash 2>/dev/null
source /home/root/hand_ws/install/setup.bash 2>/dev/null
exec /home/root/hand_ws/install/lib/qgc_track_bridge/qgc_track_bridge
