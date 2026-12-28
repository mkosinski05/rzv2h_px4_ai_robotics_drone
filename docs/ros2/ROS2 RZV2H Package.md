**`rzv2h_bringup_drone` is a ROS 2 package, but it's a launch-only metapackage.** Its `package.xml` says it's the drone product's launch package. It has no node source of its own. It contains:
- **Launch files:** `gesture.launch.py`, `active_track.launch.py`, `demo_person_centering.launch.py`, `hand_attitude.launch.py`
- **Config:** `active_track.yaml`
- **Scripts:** `mock_gesture_publisher.py`, `send_gesture.py`, `e2e_smoke_test.py`

Its `exec_depend` list pulls in the packages that contain the real nodes: `active_track_detector`, `active_track_tracker`, `active_track_selector`, `px4_follower`, `gesture_controller`, `hand_attitude_controller`, `qgc_track_bridge`, `gesture_bridge`, `gesture_classifier`, plus the message packages.

**Which launch file starts which node:**
- `active_track.launch.py`: `active_track_detector`, `active_track_tracker`, `active_track_selector`, `qgc_track_bridge`. It includes `px4_follower` only when `enable_follower` is set.
- `gesture.launch.py`: `pose_bridge`, `hand_bridge`, `mock_gesture_publisher`. The classifier and controller come from this same launch path; I didn't trace them in detail.
- `demo_person_centering.launch.py`: `px4_follower`.
- `hand_attitude.launch.py`: `hand_attitude_controller`.

**The `px4_*` nodes and PX4 modes:** yes, they're related.

- **`px4_follower`** (source: `products/drone/ros/px4_follower/src/follower_node.cpp`):
  - Subscribes to `/active_track/target`, `/perception/gestures`, and the PX4 status, position and attitude topics.
  - Publishes `/fmu/in/offboard_control_mode` and `/fmu/in/trajectory_setpoint`.
  - Only commands motion when PX4 is in OFFBOARD and armed. It doesn't arm or change mode itself.
  - Has an auto-takeoff feature: when enabled, armed, in OFFBOARD and near the ground, it climbs.
  - Its service is `/px4_follower/set_follow_enable`.
- **`px4_follower_supervisor`** is not in the ROS package. It's `board/ca55/systemd/px4-follower-enable.py`, a board-side script that calls `/px4_follower/set_follow_enable` at 5 Hz based on altitude and target state.

**This matters now:** the node list shows `/px4_follower` and `/px4_follower_supervisor` running. Earlier we stopped and disabled `px4-follower`. If the follower is still running, it publishes the same offboard and trajectory topics as `gesture_controller`. That would fight the gesture test, and if it's enabled, it could climb on its own.

Before the next test, check on the board:
```bash
systemctl is-active px4-follower px4-follower-enable
ros2 node info /px4_follower
ros2 topic info /fmu/in/trajectory_setpoint
ros2 service call /px4_follower/set_follow_enable std_srvs/srv/SetBool "{data: false}"
```
## DDS Settings

`ros2 topic info` shows how many publishers the setpoint topic has. If it's more than one, the follower is still publishing and needs to stop before the gesture test. I haven't checked the service's request type in the source, so confirm it before running the call.

**DDS settings on this project have two layers:** the ROS 2 side on the CA55 (FastDDS transport) and the PX4 side on the CR8 (Micro-XRCE-DDS client). I checked the repo files for the ROS 2 side. I did not check the PX4 side's configured XRCE port, so that part is unverified.

**ROS 2 side (CA55, Linux)**

- **`ROS_DOMAIN_ID=0`**: the services run on domain 0. An interactive shell gets 0 by default, so it matches.
- **`FASTDDS_DEFAULT_PROFILES_FILE=/home/root/fastdds_lo.xml`**: points FastDDS at a loopback-only profile. It is set by the systemd drop-in [board/ca55/systemd/custom_xrce_agent.service.d/fastdds-lo.conf](board/ca55/systemd/custom_xrce_agent.service.d/fastdds-lo.conf). The profile [board/ca55/systemd/fastdds_lo.xml](board/ca55/systemd/fastdds_lo.xml) disables the built-in transports and allows only `127.0.0.1` over UDPv4. The reason given is that multicast on all interfaces, including WiFi, was competing with the video stream and causing latency in Offboard mode.
- **Interactive shells don't have that variable.** Your earlier output showed `ros2 node list` working but topic commands silent. The fix is to export the same variable in each shell before `ros2` commands. This is the same point as step 2 of the run guide.

**PX4 side (CR8)**

- `uxrce_dds_client` is built into PX4. Topic bridging is defined in `px4/src/modules/uxrce_dds_client/dds_topics.yaml`.
- The Micro-XRCE-DDS QoS requirement noted in [docs/HAND_GESTURE_PX4_INTEGRATION_GUIDE.md](docs/HAND_GESTURE_PX4_INTEGRATION_GUIDE.md) is BEST_EFFORT reliability and TRANSIENT_LOCAL durability for the publishers the ROS node uses to talk to PX4.
- The CR8 side's XRCE agent address and port are not in what I read. Check `uxrce_dds_client` parameters on the console if you need them.

**Related but different**

- The UDP control port `50020` is an app-level socket used for demo modes. It is not DDS.

I haven't changed any files. If you want, I can add the export line to the run guide's environment section, or check the PX4 `uxrce_dds_client` parameters from the source.