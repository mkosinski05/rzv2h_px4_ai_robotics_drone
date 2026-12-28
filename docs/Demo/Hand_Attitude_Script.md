# Hand Attitude Script: How to Run It (Bench Only)

Written for: bench operators on the RZ/V2H RDK. Read the whole page before running anything.

> **Superseded:** This page describes the earlier fixed-setpoint reference script. Use the current [three-terminal bench guide](hand_attitude_script_how_to_run_it_bench_only.md) for the hand subscriber and gesture-controlled thrust behavior.

## Status: not ready to fly

The script (`hand_gesture_px4_controller.py`, from the HAND_GESTURE integration guide) is a reference design. It is not wired to any hand input, and it has behaviour that is unsafe in flight. Use it only on the bench, with **props off**, the vehicle **disarmed**, and nothing driving it from a camera.

Known issues:

| # | Issue | Effect |
|---|-------|--------|
| 1 | Nothing calls `update_hand_data()` | The script has no hand input. It sends a fixed roll and thrust. |
| 2 | Fist calls `disarm()` | A fist during flight drops the drone. Conflicts with `Goals.md` (fist holds at zero thrust). |
| 3 | Thumbs-down stops at a 0.05 floor | Thrust can't be cut to zero from the gesture. |
| 4 | No timeout when the hand is lost | The last roll and thrust are held indefinitely. |
| 5 | Roll only, no altitude control | Hand tilt moves the drone sideways. Height is open-loop and can drift. |
| 6 | The script never arms | Arming must be done by hand, which is not safe to do with this script running. |

Do not arm while this script is running. Do not use `commander arm -f`.

## Before you start

- The CA55 services are running: `systemctl is-active custom_xrce_agent`
- The vehicle is **disarmed** (`listener vehicle_status` shows `arming_state: 1`)
- **Props are off.** Confirm this before each run.
- `px4_msgs` is installed for the ROS 2 environment (the prebuilt aarch64 tarball in `external/px4_msgs_prebuilt/`)

Set the ROS 2 environment in each shell:

```bash
source /opt/ros/jazzy/setup.bash && source /home/root/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=0 FASTDDS_DEFAULT_PROFILES_FILE=/home/root/fastdds_lo.xml
```

## Step 1: Save the script outside the repo

Save the script from the integration guide as `/home/root/hand_attitude/hand_gesture_px4_controller.py`. Make it executable:

```bash
mkdir -p /home/root/hand_attitude
chmod +x /home/root/hand_attitude/hand_gesture_px4_controller.py
```

Keep it outside the build tree. The file is only a reference until items 1 and 2 above are fixed.

## Step 2: Check the topics exist

```bash
timeout 8 ros2 topic list | grep -E 'fmu/in/(offboard_control_mode|vehicle_attitude_setpoint|vehicle_command)'
```

Expected: all three topics appear. If `vehicle_attitude_setpoint` is missing, the script's attitude setpoints won't reach PX4. Stop and check the XRCE bridge before going further.

## Step 3: Start the node (props off, disarmed)

```bash
python3 /home/root/hand_attitude/hand_gesture_px4_controller.py
```

Expected log line: `Hand Gesture PX4 Controller initialized at 50 Hz.`

## Step 4: Check the heartbeat and setpoint rates

In a second shell (with the environment from above):

```bash
timeout 6 ros2 topic hz /fmu/in/offboard_control_mode
timeout 6 ros2 topic hz /fmu/in/vehicle_attitude_setpoint
```

Expected: both near 50 Hz. A gap longer than 0.5 s makes PX4 failsafe.

## Step 5: Confirm the vehicle is still disarmed

PX4 console:

```
listener vehicle_status
```

`arming_state` must read `1`. The script does not arm, so it should stay at `1`. If it reads `2`, stop, run `commander disarm`, and check again before continuing.

## Step 6: Stop

Press **Ctrl-C** in the node's shell. The script sends a disarm command on `KeyboardInterrupt`, then exits.

Confirm in the PX4 console:

```
listener vehicle_status
```

`arming_state` must read `1`. If the script was killed some other way (for example `kill -9`), no disarm is sent. Run `commander disarm` yourself in that case.

## Not covered by this run

- **Hand input.** The script does not read the camera or the hand model. Adding a subscriber that calls `update_hand_data()` is a required code change, and it needs review before any run.
- **Flight.** No flight test is approved for this script. Items 2 to 5 in the table above must be fixed first.

## Changes needed before any flight test

1. Remove the fist-disarm path, or replace it with zero thrust.
2. Allow thrust to reach zero, or add a hold-zero-thrust state.
3. Add a timeout that holds zero thrust when the hand is lost.
4. Add a subscriber that feeds hand data into `update_hand_data()`, with a dry-run flag.
5. Decide altitude control (the thrust is open-loop) and whether props stay off until it's tested.

Each change needs review. Don't flight-test the script until they are done and the bench steps above pass.
