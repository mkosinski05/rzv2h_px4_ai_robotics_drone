# Hand Attitude Script: How to Run It (Bench Only)

Written for: bench operators on the RZ/V2H RDK. Read the whole page before running anything.

## Status: bench testing only (not ready to fly)

The script consumes hand landmarks and `GestureObservation` messages, then publishes PX4 Offboard setpoints. It supports three CLI modes: `main`, `arm`, and `disarm`. Hand input is **dry-run by default**; live hand input needs the explicit `--live` flag. In live mode, thumbs-up raises thrust, thumbs-down lowers it to a 5% floor, and open palm ramps it down to zero. An optional `--gesture-arm` mode makes a sustained hand-only fist request Offboard and ARM. On the ground, PX4 may auto-disarm after landed detection. This is a bench demonstration, not a flight-safe landing or motor-stop function. Use it only with **props off**.

**Never run with propellers installed. Do not use `commander arm -f`.**

### Two things that are easy to get wrong

1. **`arm` and `--gesture-arm` spin the motors.** The one-shot `arm` command arms directly. When T3 runs `main --live --gesture-arm`, holding the hand-only fist for 2 seconds requests Offboard and ARM. The initial thrust setpoint is 10%; live gestures can then change it. Use only with props off.
2. **Dry-run does not mean no motion when armed.** Dry-run prevents hand data from changing the setpoints, but the script still publishes its 10% thrust setpoint. Do not arm it as a way to test gesture recognition.

## Files

| File | What it is |
|------|------------|
| `script/hand_gesture_px4_1.py` (repo) | The source to stage for this run. Contains the hand subscriber and `--live` flag. |
| `/home/root/hand_attitude/hand_gesture_px4_controller.py` (board) | The copy you run. The name differs from the repo file. Copy it with the new name. |

## Systemd service (one command)

The systemd unit replaces the three interactive terminals. It sets the Agent to hand view, starts the SHM hand classifier, then starts the PX4 controller with live gesture input. It conflicts with the legacy gesture, hand-attitude, QGC bridge, and person-tracking services to prevent a second setpoint publisher. The unit is installed but is not enabled at boot by default.

Install the current controller and service files from the repository root:

```bash
scp script/hand_gesture_px4_1.py board/ca55/systemd/hand-gesture.service board/ca55/systemd/start_hand_gesture.sh board/ca55/systemd/hand-gesture.env root@192.168.1.111:/tmp/
ssh root@192.168.1.111 'set -e; install -d -m 0755 /home/root/hand_attitude /etc/systemd/system /usr/bin /etc/default; install -m 0755 /tmp/hand_gesture_px4_1.py /home/root/hand_attitude/hand_gesture_px4_controller.py; install -m 0644 /tmp/hand-gesture.service /etc/systemd/system/hand-gesture.service; install -m 0755 /tmp/start_hand_gesture.sh /usr/bin/start_hand_gesture.sh; test -e /etc/default/hand-gesture || install -m 0644 /tmp/hand-gesture.env /etc/default/hand-gesture; rm -f /tmp/hand_gesture_px4_1.py /tmp/hand-gesture.service /tmp/start_hand_gesture.sh /tmp/hand-gesture.env; systemctl daemon-reload'
```

Check the SHA-256 values before starting:

```bash
sha256sum script/hand_gesture_px4_1.py
ssh root@192.168.1.111 'sha256sum /home/root/hand_attitude/hand_gesture_px4_controller.py'
```

Start only with props removed and PX4 confirmed disarmed. Starting the service publishes the Offboard heartbeat and live gesture setpoints; fist arming is disabled unless `HAND_GESTURE_ARM=1` is explicitly set in `/etc/default/hand-gesture`.

```bash
ssh root@192.168.1.111 'systemctl start hand-gesture.service'
ssh root@192.168.1.111 'systemctl status --no-pager hand-gesture.service'
ssh root@192.168.1.111 'journalctl -fu hand-gesture.service'
```

The service log should show the classifier attaching to `/rzv2h_pose` and `/rzv2h_hand`, then the controller initializing at 50 Hz and reporting live hand gestures. Stop it with:

```bash
ssh root@192.168.1.111 'systemctl stop hand-gesture.service'
```

Stopping sends SIGINT to the controller, which requests DISARM, then restores the Agent to normal person view. Verify PX4 reports `arming_state: 1`. To allow fist arming for a later props-off bench run, edit `/etc/default/hand-gesture` to set `HAND_GESTURE_ARM=1`, then restart the unit. It remains `0` by default.

Check the board copy is the current version:

```bash
grep -c "DRY RUN" /home/root/hand_attitude/hand_gesture_px4_controller.py
```

Expected: `1` or more. Also compare the workstation and board SHA-256 values after copying; the marker alone does not prove that the board copy matches the source.

## Script CLI Modes

| Command | Behavior |
|---------|----------|
| `main` | Runs the 50 Hz `OffboardControlMode` heartbeat and `VehicleAttitudeSetpoint` loop until stopped. Subscribes to hand landmarks and gestures. Dry-run by default; it does not arm. `Ctrl-C` sends disarm. |
| `main --live` | Same as `main`, but calls `update_hand_data()` on each usable hand frame. Hand tilt changes roll; a gesture must remain recognized for 0.75 s before it changes thrust. Thumbs-up/down then change thrust in 1% steps every 0.25 s; open palm ramps it down at 5% per second to zero. |
| `main --live --gesture-arm` | Same live controls, plus one arm request when the **hand-only** `HAND_FIST` remains continuously recognized for 2 s. It requires fresh PX4 status, disarmed state, passing preflight, no failsafe, and a live Offboard stream. One attempt is made per fist; release and show the fist again to retry. Do not also run the separate `arm` command. |
| `arm` | Requires T3's Offboard heartbeat, waits 1.2 s, then requests Offboard and ARM without publishing a second setpoint stream. It waits up to 5 s for each ACK and checks fresh PX4 vehicle status if an ACK is lost. **Requires `main` running in another shell.** |
| `disarm` | Sends one disarm command and exits. |

## Hand input behaviour

| Input | Dry run (default) | With `--live` |
|-------|-------------------|---------------|
| Hand tilt (wrist to middle-MCP) | Logged only | Roll follows the tilt, clamped to ±25°, with a ±2° deadband |
| Hand lost (no frame for 0.5 s) | Logged only | Roll returns to 0; thrust holds its last value |
| Hand-only `HAND_THUMBS_UP` / `HAND_THUMBS_DOWN` | Logged when recognized | After 0.75 s of continuous recognition, changes thrust by 1% every 0.25 s; bounds are 5–30% |
| Hand-only `HAND_OPEN_PALM` | Logged when recognized | After 0.75 s of continuous recognition, ramps thrust down at 5% per second to 0. PALM behavior is unchanged; it does not directly send a DISARM command. |
| Hand-only `HAND_FIST` | Logged when recognized | Observation only by default. With `main --live --gesture-arm`, a continuous 2 s hold requests Offboard and ARM after PX4 state/preflight checks. |
| Hand-only `HAND_POINT`, `HAND_PINCH` | Logged when recognized | Observation only; no motor action |
| Body-pose `OBS_OPEN_PALM` | Ignored by the hand controller | No action; only hand-only `HAND_OPEN_PALM` controls thrust |
| Body-pose `OBS_FIST` | Ignored by the hand controller | It cannot arm or disarm and cannot interrupt the hand-only FIST hold timer. |

`main` starts with a 10% thrust setpoint (`0.10`). Dry run only logs the recognized labels. Live thrust and roll controls require `--live`; fist arming separately requires `--gesture-arm`. Open palm reaches zero thrust without changing its existing controller behavior; it is not a substitute for a controlled landing. On the ground, PX4's land detector may auto-disarm according to `COM_DISARM_LAND` after it determines that the vehicle has landed.

## What `/perception/gestures` publishes

`gesture_classifier` has separate body-pose and hand-shape paths. Body-pose observations come from `HumanPose2DArray` frames on `/perception/poses`. In hand view, the SHM path reads the agent's 21 hand landmarks, publishes `/perception/hand_landmarks`, and classifies supported shapes directly from those landmarks. It publishes these `OBS_CUSTOM` labels on `/perception/gestures` with vocabulary `hand_v1`: `HAND_OPEN_PALM`, `HAND_FIST`, `HAND_THUMBS_UP`, `HAND_THUMBS_DOWN`, `HAND_POINT`, and `HAND_PINCH`. Thumb direction is determined from its vertical direction in the camera image; up/down accepts a thumb slant of about 50 degrees from vertical while the other fingers are curled. A fist requires all five fingers, including the thumb, to be curled, so an extended diagonal thumb is not treated as a fist. Pinch requires both thumb and index to be extended and their tips close, with the remaining fingers curled, so a curled fist is not classified as pinch. Hand-only recognition does not require the person's full body or a locked person track; the hand must be inside the camera view and detected clearly.

The controller maps `HAND_THUMBS_UP`, `HAND_THUMBS_DOWN`, and `HAND_OPEN_PALM` to thrust changes in `main --live`. Only the `hand_v1` `HAND_FIST` label can trigger arming, and only with `--gesture-arm`; the controller ignores body-pose and QGC bridge messages so they cannot reset the fist hold timer. `HAND_POINT` and `HAND_PINCH` remain observations only. The classifier source must be rebuilt and installed for it to emit the new `HAND_THUMBS_DOWN` label; copying only the Python script to the board is not enough.

When no pose frame arrives for 3 seconds, the classifier logs `pose stream stale > 3.0s - publishing NONE` and publishes one body-pose `NONE` observation for that stale transition. It does not keep publishing `NONE` on every timer tick. Hand shapes are published when the hand classifier recognizes them; ambiguous or unsupported frames may still leave the controller showing `gesture=NONE` after the 0.5-second gesture timeout. When `active-track` also runs `qgc_track_bridge`, `/perception/gestures` can have a second publisher; use the `label` and `vocabulary` fields to identify the hand observations.

## Manual three-terminal layout (fallback)

- **T1:** From the workstation, stage the file in Step 1. Then connect to the CA55, do Steps 2–3, and leave the classifier launch running.
- **T2:** Use a second CA55 shell for Steps 4–5.
- **T3:** Use a third CA55 shell for Step 6 and leave `main` running while checking its output.

Replacing the Python file does not update a running T3 process. Restart T3 only after PX4 is confirmed disarmed; a running controller process keeps the code it loaded at startup.

## Before you start

- The CA55 services are running: `systemctl is-active custom_xrce_agent`
- The vehicle starts **disarmed** (`listener vehicle_status` shows `arming_state: 1`)
- **Props are off.** Confirm this before every run.
- `px4_msgs` is installed for the ROS 2 environment (the prebuilt aarch64 tarball in `external/px4_msgs_prebuilt/`)

### ROS 2 environment (read this carefully)

Set the environment in **every shell** you open:

```bash
unset LD_LIBRARY_PATH
source /opt/ros/jazzy/setup.bash && source /home/root/ros2_ws/install/setup.bash
export LD_LIBRARY_PATH=/opt/ros/jazzy/lib:/home/root/ros2_ws/install/lib:$LD_LIBRARY_PATH
export ROS_DOMAIN_ID=0 FASTDDS_DEFAULT_PROFILES_FILE=/home/root/fastdds_lo.xml
```

**Never set `LD_LIBRARY_PATH` to a single path.** That replaces the ROS 2 library path. `rclpy` then fails with `librcl_action.so: cannot open shared object file`, and `ros2` commands fail or hang. Always append, as above.

Wrap ROS 2 CLI commands in `timeout`. A hung `ros2 node list` or `ros2 topic info` has come from the discovery problem, not from the running nodes. If the CLI stops responding, reset the daemon:

```bash
timeout 10 ros2 daemon stop
timeout 10 ros2 daemon start
```

## Step 1: Copy the script to the board

```bash
# From the workstation, at the repository root:
ssh root@192.168.1.111 'mkdir -p /home/root/hand_attitude'
scp script/hand_gesture_px4_1.py root@192.168.1.111:/home/root/hand_attitude/hand_gesture_px4_controller.py
ssh root@192.168.1.111 'chmod +x /home/root/hand_attitude/hand_gesture_px4_controller.py; grep -c "DRY RUN" /home/root/hand_attitude/hand_gesture_px4_controller.py; sha256sum /home/root/hand_attitude/hand_gesture_px4_controller.py'
sha256sum script/hand_gesture_px4_1.py
```

The two SHA-256 values should match. Keep the runtime copy outside the build tree.

## Step 2: Check for conflicting nodes

Once `main` is running, it must be the only publisher of `/fmu/in/offboard_control_mode`. Before Step 6, expect zero publishers.

```bash
timeout 5 ps aux | grep -iE 'gesture_controller|gesture_classifier' | grep -v grep
```

- **`gesture_controller_node` must not run.** It is a second heartbeat publisher. It is disabled, but it still publishes on the same topic.
- **`px4-follower` and `hand_attitude` must not run.** They publish setpoints on `/fmu/in/*`.

To stop the `ros2-gesture` service, which runs both the classifier and `gesture_controller`:

```bash
systemctl stop ros2-gesture
```

Don't kill the PIDs directly. The service can restart them.

## Step 3: Start the hand-data chain (classifier only)

The hand landmarks come from `gesture_classifier`. Run the classifier alone so it does not start `gesture_controller`:

```bash
ros2 launch gesture_classifier gesture_classifier.launch.py pose_source:=shm
```

Leave this running in its own terminal. Expected log lines:

- `SHM queues opened: /rzv2h_pose /rzv2h_hand`
- `source=shm listening on ...`

If you see `pose stream stale > 3.0s - publishing NONE`, no body-pose frame is reaching the classifier. This is separate from whether hand landmarks are arriving; check those in Step 5. The classifier emits one stale body-pose `NONE`, then waits for a pose frame while the separate hand-shape path continues.

## Step 4: Put the camera in hand view

The hand-landmark stream starts after the agent is in hand view. Send the command once, with `active-track` running:

```bash
systemctl start active-track
sleep 8
python3 -c 'import socket,json; socket.socket(socket.AF_INET,socket.SOCK_DGRAM).sendto(json.dumps({"demo_mode":"active_track","view_mode":"hand","conf_min":0.15,"draw_skeleton":True}).encode(),("127.0.0.1",50020))'
sleep 5
systemctl is-active active-track px4-follower
```

Expected: `active-track` is `active`, and `px4-follower` is `inactive`. If `px4-follower` is active, stop it before going on. The classifier must include the updated hand-shape code before `HAND_THUMBS_DOWN` will appear.

This enables hand inference. A hand alone is enough for the `HAND_*` observations; the person's upper body does not need to be in view. Body-pose observations still need pose frames, and any behavior that depends on a locked person track needs a valid selector target. If testing those body-pose observations, check `/active_track/tracks` and `/active_track/locked_track_id`; an empty track list or lock ID `0` means there is no selected person.

## Step 5: Verify the topics and publishers

```bash
timeout 15 ros2 topic hz /perception/hand_landmarks
timeout 15 ros2 topic info /perception/gestures --verbose
timeout 30 ros2 topic echo /perception/gestures --field label | awk '/^HAND_/ && !seen[$0]++ { print; fflush() }'
timeout 10 ros2 topic echo --once /perception/gestures
timeout 15 ros2 topic info /fmu/in/offboard_control_mode --verbose | grep -E 'Publisher count|Node name'
```

Expected:
- `hand_landmarks` shows a rate while a hand is in view. In the verified run it was about 30 Hz.
- Holding the selected shapes in hand view produces `HAND_OPEN_PALM`, `HAND_FIST`, `HAND_THUMBS_UP`, `HAND_THUMBS_DOWN`, `HAND_POINT`, and `HAND_PINCH` labels. The hand labels are `OBS_CUSTOM` observations in vocabulary `hand_v1`.
- `/perception/gestures` may show both `gesture_classifier` and `qgc_track_bridge` publishers when `active-track` is running. Check `label` and `vocabulary`, not just the publisher count.
- Before T3 starts, `/fmu/in/offboard_control_mode` should have **zero** publishers. The script has not started yet. If another publisher is present, return to Step 2.

## Step 6: Start `main` (dry run, props off)

In its own terminal:

```bash
python3 /home/root/hand_attitude/hand_gesture_px4_controller.py main
```

Expected:
- `Hand Gesture PX4 Controller initialized at 50 Hz.`
- About once per second, `DRY RUN: gesture=... wrist=(...) mcp=(...)` while a hand is in view.
- Controller logs normalize the three active labels to `THUMBS_UP`, `THUMBS_DOWN`, and `OPEN_PALM`; passive labels remain `HAND_*`. `gesture=NONE` can appear when the hand is lost, the shape is ambiguous, or the latest label becomes stale.
- `main` publishes the Offboard heartbeat at about 50 Hz but does not ARM. Keep T3 running while PX4 needs the Offboard signal; stopping T3 stops that heartbeat and can bring back the `No offboard signal` warning.

Check the vehicle has not changed: `listener vehicle_status` shows `arming_state: 1`, and `listener actuator_motors` is at idle.

Check the heartbeat rate is about 50 Hz (not 100), which confirms only one publisher:

```bash
timeout 15 ros2 topic hz /fmu/in/offboard_control_mode
```

Now the Offboard topic should have **one** publisher named `hand_gesture_px4_controller`. A second publisher means another controller is still running; stop and resolve it before continuing.

To enable fist arming, stop the current T3 process while PX4 is disarmed, then use this command in T3 instead of `main` or `main --live`:

```bash
python3 /home/root/hand_attitude/hand_gesture_px4_controller.py main --live --gesture-arm
```

Keep props off. T3 logs `Hand-only HAND_FIST recognized` when the hand classifier sees the required hand label. Keep holding for 2 seconds; then T3 requests Offboard and ARM if PX4 status and preflight checks pass. To use the separate one-shot `arm` command instead, run T3 without `--gesture-arm`.

## Step 7: Arm (separate motor bench test; props off only)

Use either this one-shot `arm` command or the opt-in fist-arm mode from Step 6; do not use both in the same run. This command is a motor bench test. Review the current arming checks, confirm props are off, and keep T3 running without `--gesture-arm` while issuing the command from another terminal:

```bash
python3 /home/root/hand_attitude/hand_gesture_px4_controller.py arm
```

Expected log output:
```text
Sending OFFBOARD mode command to PX4...
PX4 ACK cmd=176: ACCEPTED
Sending ARM command to PX4...
PX4 ACK cmd=400: ACCEPTED
```

Expected in the PX4 console: `arming_state: 2` and `nav_state: 14`. The motors run at the initial 10% thrust setpoint. With `main --live`, the mapped hand gestures can change that thrust while the vehicle is armed; do not test this with propellers installed.

If PX4 refuses to arm, read the reason it prints. Do not use `-f`.

If the script times out waiting for an ACK for command 176 or 400, do not treat the attempt as success or immediately retry. The updated script waits up to 5 seconds and uses a fresh `/fmu/out/vehicle_status` state as confirmation if a best-effort ACK is lost. If it still reports a timeout, inspect `arming_state` and `nav_state` in PX4 before doing anything else: an ACK timeout does not establish the final vehicle state, and command 400 is used for both ARM and DISARM. If `pre_flight_checks_pass` is false, read `commander check` in the PX4 console or QGC's Arming Check Report and resolve the reported blocker; do not bypass it. Also confirm T3 is running and the Offboard heartbeat and PX4 ACK publisher are present.

### Known arming blockers (from the last runs)

- **High accelerometer bias.** `commander check` reported `Preflight Fail: High Accelerometer Bias`, and the accelerometer has since been recalibrated. A temperature change can affect the EKF's estimated accelerometer bias. If the warning remains, keep the vehicle disarmed, let the controller settle at the current temperature, then capture the complete `commander check` and QGC Arming Check Report. Do not keep repeating calibration or bypass the check without reviewing the full diagnostic.
- **GPS checks fail indoors.** `commander check` reported `GPS PDOP too high` and `not enough GPS Satellites`. `COM_ARM_WO_GPS=1` lets arming proceed with a warning. To skip the GPS checks entirely, set `SYS_HAS_GPS 0` and reboot. This is a change, so review it first. It has not been applied.
- **`param save` failed earlier with `errno=9`.** Confirm a parameter change survives a reboot before relying on it.

## Step 8: Disarm and stop

1. Stop `main` with **Ctrl-C** in its terminal. This sends a disarm.
2. Disarm from the CLI if needed:
   ```bash
   python3 /home/root/hand_attitude/hand_gesture_px4_controller.py disarm
   ```
3. Confirm `arming_state: 1` in the PX4 console:
   ```
   listener vehicle_status
   ```
4. If the script was killed with `kill -9`, no disarm is sent. Run `commander disarm` in the PX4 console.
5. Stop the classifier in T1 with **Ctrl-C**.
6. If Step 4 started `active-track` for this run, stop it. An intentional SIGINT stop can leave the unit marked `failed`; clear that stopped-unit flag with `systemctl reset-failed active-track`.
7. If `ros2-gesture` was active before Step 2 and you want to restore that setup, start it only after the manual classifier has stopped: `systemctl start ros2-gesture`.

## Bench run log

| Date | Result |
|------|--------|
| Dec 14 | Steps 1 to 6 of the earlier run (topics, `main`, heartbeat at ~50 Hz, `arming_state` 1 during run, `kill -INT` exit to `arming_state` 1). |
| Dec 15 | Arm test: the vehicle was armed while the controller was live, and motors spun. Props were reported off. Disarmed afterwards. |
| Dec 16 | Hand data reached the script: `DRY RUN` lines with real wrist and MCP coordinates. Classifier was run alone (`gesture_controller` stopped). Still waiting for the hand-view step and the one-publisher check to pass. |
| Dec 17 | Verified with `hand_gesture_px4_1.py`: hand landmarks published at ~30 Hz and the script logged real coordinates. `track_id` was 0, `/active_track/tracks` was empty, and the pose classifier only emitted its stale `NONE`; no fresh gesture sample arrived. With `main` running, Offboard had one publisher at ~50.2 Hz. Ctrl-C DISARM was accepted; PX4 remained disarmed (`arming_state: 1`, `nav_state: 14`). No ARM command was run. The original service state was restored afterward. |
| Dec 17 | Deployed the hand-only classifier fix after a successful board build and 19 passing classifier tests. The hand-view topic emitted all five `HAND_*` labels, and T3 logged recognized hand labels. OffboardControlMode ran at ~50.1 Hz from one `hand_gesture_px4_controller` publisher. PX4 stayed disarmed (`arming_state: 1`, `nav_state: 14`); `pre_flight_checks_pass` was true. No ARM command was run. |
| Dec 17/18 | The hand labels appeared in T3. T3 was stopped with Ctrl-C before `arm` was attempted; `arm` timed out waiting for the command-176 mode ACK and did not proceed to its ARM command. A separate `main --live` process was found and stopped during follow-up. PX4 later reported armed; the operator ran `commander disarm` and confirmed `arming_state: 1`. No further arm test was made. |
| Dec 17/18 | With a separate `main --live` process running, `arm` received accepted ACKs for command 176 (Offboard mode) and command 400 (ARM). The operator then ran `force_disarm_px4.py`, which received an accepted forced DISARM. Follow-up status was `arming_state: 1`, `nav_state: 14`, and `pre_flight_checks_pass: true`; OffboardControlMode had one publisher. Props were confirmed off. No flight was attempted. |
| Dec 17/18 | Later `arm` attempts were intermittent: command 176 timed out twice; another attempt got command 176 accepted but timed out waiting for command 400. Follow-up status was disarmed (`arming_state: 1`) with `pre_flight_checks_pass: false`. The separate `main --live` process was publishing OffboardControlMode at ~50 Hz from one publisher. Do not retry until `commander check` or the QGC Arming Check Report identifies the current preflight blocker. |
| Dec 17/18 | `commander check` identified `Preflight Fail: High Accelerometer Bias`. PX4 was disarmed. Resolve through the guided accelerometer calibration and re-run the check before any arm attempt. |
| Dec 18 | Rebuilt and installed `gesture_classifier` on the CA55 with tests disabled, copied the updated controller, and ran `main --live` with props off and PX4 disarmed. `HAND_THUMBS_UP` raised the setpoint from 0.10 to the 0.30 cap; `THUMBS_DOWN` reduced it to the 0.05 floor; `HAND_OPEN_PALM` ramped it from 0.24 to 0.00. The stable-label confirmation was raised to 0.75 s after observing label flicker. Ctrl-C sent an accepted DISARM; final `arming_state` was 1. No ARM or motor test was run. A fresh thumbs-down label was not observed during the additional zero-thrust edge check. |
| Dec 18 | Arm timeout follow-up: `commander check` reported `Preflight check: OK`; the earlier `arm` attempts still had intermittent command 176/400 ACK timeouts. The controller checks for T3's Offboard heartbeat, lets it prestream for 1.2 s, waits up to 5 s for command ACKs, checks matched ROS command/ACK endpoints, and can confirm final Offboard/arming state from a fresh `VehicleStatus` sample if a best-effort ACK is lost. The one-shot `arm` helper no longer publishes a second setpoint stream. The PALM thrust ramp is unchanged. |
| Dec 18 | Deployed the updated controller to `/home/root/hand_attitude/hand_gesture_px4_controller.py`; local and board SHA-256 match, and syntax-only compilation passed on both. Restarted T3 with the updated file. PX4 remained disarmed (`arming_state: 1`, `nav_state: 14`, `pre_flight_checks_pass: true`), and OffboardControlMode had one publisher and one PX4 subscriber. `latest_disarming_reason: 6` is the PX4 safety button. No ARM or motor test was run. |
| Dec 18 | Deployed opt-in gesture arming: only hand-only `HAND_FIST` from `hand_v1`, held continuously for 2 s, can request Offboard and ARM. The controller requires a fresh disarmed VehicleStatus, passing preflight, no failsafe, a continuous Offboard stream, and command/ACK endpoints. A fist attempt is single-shot until the hand releases. Local and board SHA-256 match; both syntax checks passed. I stopped the duplicate T3 process started from this session; the remaining T3 is `main --live` without `--gesture-arm`, so gesture arming is not active yet. Final status was disarmed, preflight passed, and Offboard had one publisher/subscriber. No gesture ARM or motor test was run. |

Notes:
- The XRCE link to CR8 stalled for about 15 s during one run (`Data path stalled`). It recovered. Check it before the next arm test.
- `pre_flight_checks_pass` read `True` during the Dec 17 heartbeat check; an earlier XRCE stall had left it `False`. Run `commander check` again before any separate arm test.

## Not covered by this run

- **Thumbs-down at zero thrust.** The code leaves a value below the 5% floor unchanged, but a fresh thumbs-down label did not arrive during the live zero-thrust edge check.
- **Armed motor operation or flight.** The live setpoint response was checked while disarmed and props off only. Palm commands zero thrust; hand loss holds the last thrust. PX4 may independently auto-disarm after landed detection. Do not use this behavior in flight.

## Changes needed before any flight test

1. Review and verify the revised command-ACK/status handling during a separate props-off bench arm check.
2. Add a hand-loss thrust failsafe. The current `--live` timeout only resets roll and holds the last thrust.
3. Replace open-loop thrust with a flight-safe altitude/landing controller before any flight use.
4. Resolve the GPS arming checks for the indoor test.

Each change needs review. Don't flight-test the script until they are done and the bench steps above pass.
