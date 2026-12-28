---
name: hand-gesture-handoff
description: Handoff for the RZ/V2H hand-gesture to PX4 bench demo. Use when continuing the hand_gesture_px4_controller.py work, the hand-landmark dry-run test, or the ros2-gesture/classifier setup on the board (root@192.168.1.111).
---
# Hand gesture demo handoff (RZ/V2H, PX4 + ROS 2)

Read this first. The previous session ended here. Bench only, props off.

## Safety rules (always)

- **Props off** for every bench, hand, and flight-control test. Never attach propellers.
- **Never use `commander arm -f`.** Use plain `commander arm`.
- **Disarm first** on any surprise: `commander disarm` in the PX4 console, then confirm `listener vehicle_status` shows `arming_state: 1`.
- **`arm` spins the motors** at a fixed 10% thrust once `main` is running. This happens even in dry run, with or without a hand in view. Do not run `arm` unless the user has confirmed props are off and the dry-run test passed.
- **Do not restart `custom_xrce_agent`** casually. It resets the CR8 and causes the startup beep. Warn the user first.
- Do not commit or push unless asked. Do not delete files on the board without approval.

## Board access

- Board: `root@192.168.1.111` (CA55, hostname `ubuntu`).
- SSH from this sandbox has been blocked by the network sandbox. If `Network is unreachable` appears, ask the user to run the commands on the board, or to add the SSH command to `sandbox.excludedCommands`. The user has been running the commands on the board directly and pasting output.
- Use `$TMPDIR` for temp files, not `/tmp`.

## ROS 2 environment (common failure)

Set the environment in every shell. **Do not overwrite `LD_LIBRARY_PATH`.**

```bash
unset LD_LIBRARY_PATH
source /opt/ros/jazzy/setup.bash && source /home/root/ros2_ws/install/setup.bash
export LD_LIBRARY_PATH=/opt/ros/jazzy/lib:/home/root/ros2_ws/install/lib:$LD_LIBRARY_PATH
export ROS_DOMAIN_ID=0 FASTDDS_DEFAULT_PROFILES_FILE=/home/root/fastdds_lo.xml
```

- Setting `LD_LIBRARY_PATH` to one path removes `/opt/ros/jazzy/lib`. `rclpy` then fails with `librcl_action.so: cannot open shared object file`, and `ros2` commands hang. The previous session caused this by giving that instruction. Don't repeat it.
- Wrap CLI calls in `timeout`. If `ros2 node list` or `ros2 topic info` hang or return nothing, reset the daemon: `timeout 10 ros2 daemon stop; timeout 10 ros2 daemon start`.
- A `topic echo` or `hz` that prints nothing is not proof the topic is silent. Check the publisher with `ros2 topic info -v` first.

## Architecture (what must run)

| Component | Role | Status |
|---|---|---|
| `custom_xrce_agent` | Camera, DRP-AI inference, shared memory to the classifier, PX4 link | Keep running. Active. |
| `gesture_classifier` (`classifier_node`) | Publishes `/perception/hand_landmarks` and `/perception/gestures` | Run **alone** with `ros2 launch gesture_classifier gesture_classifier.launch.py pose_source:=shm` |
| `active-track` (detection, tracker, selector) | Track locks. Gestures are reported for the locked track. | Start with `systemctl start active-track` |
| `hand_gesture_px4_controller.py main` | Heartbeat and attitude setpoint. Subscribes to hand data. Dry run by default. | The script under test |
| `ros2-gesture` service | Starts classifier **and** `gesture_controller` | **Stop it** for this test. `gesture_controller` is a second `/fmu/in/offboard_control_mode` publisher. |
| `px4-follower` | Publishes setpoints on `/fmu/in/*` | Must be `inactive` |
| `hand_attitude` | Conflicts with the above | Must not run |

Hand-view mode: the agent only produces hand data after this UDP command (port 50020):

```bash
python3 -c 'import socket,json; socket.socket(socket.AF_INET,socket.SOCK_DGRAM).sendto(json.dumps({"demo_mode":"active_track","view_mode":"hand","conf_min":0.15,"draw_skeleton":True}).encode(),("127.0.0.1",50020))'
```

The classifier log line `pose stream stale > 3.0s - publishing NONE` means no data is arriving from the agent yet.

## Script

- Source: `script/hand_gesture_px5_controller.py` (repo). The board copy must be `/home/root/hand_attitude/hand_gesture_px4_controller.py`. The names differ, so copy with the rename.
- Check the board copy: `grep -c "DRY RUN" /home/root/hand_attitude/hand_gesture_px4_controller.py` should be `1` or more.
- Modes: `main` (heartbeat plus setpoint loop, dry run by default), `main --live` (feeds hand tilt into roll), `arm`, `disarm`.
- Subscribers: `/perception/hand_landmarks` (`HandKeypoints2D`, wrist = keypoint 0, middle MCP = keypoint 9, confidence threshold 0.3) and `/perception/gestures` (`GestureObservation`). Gestures are considered stale after 0.5 s and ignored from other tracks.
- Thrust is **fixed at 0.10**. Nothing in the script changes thrust from a gesture. Fist calls `disarm()` when `update_hand_data()` runs. In live mode, hand loss resets roll to 0 but not thrust.

## Current state (as of the end of this session)

Verified:
- Board services: `custom_xrce_agent` active. `ros2-gesture` was started and stopped during the session. `active-track` active. `px4-follower` inactive.
- Earlier bench run: `main` with the 50 Hz heartbeat and setpoint at about 50 Hz each. `arming_state` stayed 1 during the run. Exit by `kill -INT` gave `arming_state` 1.
- Dry run: `DRY RUN: gesture=NONE wrist=(...) mcp=(...)` lines printed with real coordinates. Hand data reached the script.
- Classifier alone: started, shared memory opened, listening. It logged a stale-pose warning until hand view was enabled.
- Two `/fmu/in/offboard_control_mode` publishers were seen when `gesture_controller` was running. The cause was identified and `ros2-gesture` was stopped.

Not yet verified:
- Publisher count of 1 on `/fmu/in/offboard_control_mode` after the classifier-only launch.
- Heartbeat rate about 50 Hz (not 100) with the classifier-only setup.
- Hand view active after the classifier-only launch, and `DRY RUN` gestures other than NONE.
- Any `arm` run in the current configuration. Do not arm until the above pass.

Known blockers and open items:
1. **PX4 arming checks.** `commander check` reported `GPS PDOP too high` and `not enough GPS Satellites` indoors. `COM_ARM_WO_GPS=1` lets arming proceed with a warning. `SYS_HAS_GPS 0` (reboot required) would skip the GPS checks. Not applied. Needs the user's decision.
2. **XRCE stall.** `uxrce_dds_client: Data path stalled ... reconnecting` happened once for about 15 s. It recovered. Re-check before the next arm.
3. **`pre_flight_checks_pass`** read False after the stall. Not re-checked.
4. **Logger `fsync` errors** (`fsync-ack timeout`, `periodic fsync failed errno:5`). Repeating on every session. Open item.
5. **Lock path.** Gesture reporting depends on a locked track. Stock QGC cannot click-lock yet. `active_track/locked_track_id` must match the tracked person.
6. **Gesture mapping gap.** The user wants thumbs-up up, thumbs-down down, palm stop. The deployed classifier does not emit thumbs. The classifier source has a `thumbs_up` heuristic in `hand_geometry.hpp`, but it is unused. There is no thumbs-down. Palm is the lock gesture, not stop. The docs (`HAND_GESTURE_PX4_INTEGRATION_GUIDE.md`, `Goals.md`) describe conflicting designs. Needs the user's decision before any code change.
7. **Script safety.** Fist-disarm, thrust floor 0.05 on thumbs-down, no thrust zero, no thrust hold on hand loss, roll-only, open-loop altitude. Changes are listed in the bench doc.

## Docs to read

- `docs/Demo/hand_attitude_script_how_to_run_it_bench_only.md`: the run procedure (updated this session).
- `docs/Demo/Run.md`: body-pose and hand-view steps for `gesture_controller`.
- `docs/Demo/Goals.md`: demo plan and the controller comparison.
- `docs/HAND_GESTURE_PX4_INTEGRATION_GUIDE.md`: throttle-based design. Conflicts with the others.

## Session mistakes to avoid repeating

- Gave a `LD_LIBRARY_PATH=...` **overwrite** instruction, which broke `rclpy`. Always append.
- Said the controller was fine before confirming the state. Use the journal (`journalctl -u ros2-gesture`) to confirm `set_mode` history, and `ps` to confirm which processes run.
- Suggested running `arm` while the gesture controller was live. The motors ran with props reported off. Confirm props off every time, and do not run `arm` as part of a test that is only meant to check hand data.

## First steps for the next agent

1. Confirm the board state with the user: props off, vehicle disarmed (`listener vehicle_status`, `arming_state: 1`).
2. Check the processes: `timeout 5 ps aux | grep -iE 'gesture_controller|gesture_classifier|hand_gesture' | grep -v grep`. `gesture_controller` must not appear.
3. Check the publisher count on `/fmu/in/offboard_control_mode` is 1, with only `hand_gesture_px4_controller`.
4. Confirm the classifier is running alone and the hand-view command has been sent. Confirm `DRY RUN` lines appear with hand data.
5. Ask the user for decisions on: GPS arming checks (`SYS_HAS_GPS`), the palm-lock vs palm-stop mapping, and whether to fix the fist-disarm and thrust-floor items before any live test.
6. Do not arm until steps 1 to 5 pass and the user confirms props off.
