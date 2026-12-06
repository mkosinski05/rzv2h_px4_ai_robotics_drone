# Gesture and YOLOX Hand Detection Debug Session

This runbook records the commands and expected results used to debug the
board-side gesture pipeline. It combines the `gesture_controller`,
`gesture_classifier`, XRCE agent, YOLOX hand detector, and hand landmark
model checks.

> **Safety:** Keep propellers off during all bench tests. Do not run
> `demo_hand_live.sh` or arm the vehicle until the detector and controller
> behavior have been verified. The live demo sends a bench OFFBOARD permit
> and starts a PX4 attitude/setpoint controller.

## 1. Understand the pipeline

The components are separate:

```text
Camera
  -> CustomXRCEAgent
       -> YOLOv8 pose/person detector
       -> optional YOLOX hand-box detector
       -> optional 21-point hand landmark detector
  -> POSIX shared memory
       -> gesture_classifier ROS 2 node
       -> /perception/gestures
       -> gesture_controller ROS 2 node
       -> PX4 control topics
```

`custom_xrce_agent.service` does the camera capture and DRP-AI inference.
The gesture service starts the ROS 2 classifier and controller:

```bash
ros2 launch rzv2h_bringup_drone gesture.launch.py \
  classifier:=true bridge:=false pose_source:=shm
```

The agent and gesture service use the board environment:

```bash
systemctl cat custom_xrce_agent.service
systemctl cat ros2-gesture.service
grep -E '^(AI_MODEL|AI_MODEL_FALLBACK|HAND_MODEL|HAND_MODEL_YOLOX|HAND_YOLOX_DEBUG|HAND_YOLOX_CONF|CAM_WIDTH|CAM_HEIGHT|CAM_FPS|RZV_TEST_IMAGE|VIEW_MODE)' \
  /etc/default/custom_xrce_agent
```

Expected:

- `custom_xrce_agent.service` is active and reading
  `/etc/default/custom_xrce_agent`.
- `ros2-gesture.service` has one classifier and one controller process.
- `AI_MODEL` points to the deployed pose model.
- `HAND_MODEL` points to the deployed hand-landmark model, if installed.
- `HAND_MODEL_YOLOX` points to the deployed YOLOX hand model, if installed.

## 2. Start the gesture ROS nodes without inference/model add-ons

For a controller-only communication test:

```bash
ros2 launch rzv2h_bringup_drone gesture.launch.py \
  classifier:=false bridge:=false mock_gesture:=false
```

Expected startup output:

```text
gesture_controller ready. enabled=false, indoor_test=1, dry_run=0
```

Starting the controller alone does not enable control. Test the service in
dry-run mode:

```bash
ros2 service call /gesture_controller/set_mode \
  drone_gesture_msgs/srv/SetGestureMode \
  "{enable: true, max_vx_mps: 0.0, max_vy_mps: 0.0, max_vz_mps: 0.0, max_yaw_rate_rps: 0.0, dry_run: true}"
```

Expected:

```text
success=True
message='enabled (dry_run)'
```

View controller state:

```bash
ros2 topic echo /gesture_controller/state
```

Expected initial state:

- `state: 1` (`IDLE`)
- `locked_track_id: 0`
- `last_gesture: 0`
- all commanded velocities and yaw rate are zero

Disable the controller afterward:

```bash
ros2 service call /gesture_controller/set_mode \
  drone_gesture_msgs/srv/SetGestureMode \
  "{enable: false, max_vx_mps: 0.0, max_vy_mps: 0.0, max_vz_mps: 0.0, max_yaw_rate_rps: 0.0, dry_run: true}"
```

## 3. Publish synthetic gesture observations

With only the controller running, publish a hand-tilt-type observation:

```bash
ros2 topic pub --once /perception/gestures \
  rzv2h_hri_msgs/msg/GestureObservation \
  "{track_id: 7, observation: 8, confidence: 0.9, hold_frames: 30}"
```

Publish another observation to compare classification:

```bash
ros2 topic pub --once /perception/gestures \
  rzv2h_hri_msgs/msg/GestureObservation \
  "{track_id: 7, observation: 6, confidence: 0.9, hold_frames: 30}"
```

Verify publication and subscription:

```bash
ros2 topic info /perception/gestures --verbose
ros2 topic hz /perception/gestures
ros2 topic echo --once /perception/gestures
```

Expected:

- one publisher (`gesture_classifier`, or the test publisher)
- one subscription (`gesture_controller`)
- the topic type is `rzv2h_hri_msgs/msg/GestureObservation`

This test validates ROS communication and controller state, not camera
inference or DRP-AI model quality.

## 4. Check XRCE agent and shared-memory startup

Start the agent and gesture pipeline:

```bash
systemctl restart custom_xrce_agent.service
systemctl restart ros2-gesture.service
systemctl status --no-pager -l custom_xrce_agent.service
systemctl status --no-pager -l ros2-gesture.service
```

Check startup:

```bash
journalctl -u custom_xrce_agent.service -b --no-pager |
  grep -Ei 'SHM queues|YoloDetector|YoloxHand|HandLM|DRP-AI|camera|Streaming started|error|failed'

journalctl -u ros2-gesture.service -b --no-pager |
  grep -Ei 'SHM queues opened|listening on|fatal|error|failed|gesture_controller ready'
```

Expected successful startup lines include:

- `[AI] SHM queues ready: /rzv2h_pose /rzv2h_hand`
- `[YoloDetector] Model and PreRuntime loaded successfully`
- `[YoloxHand] Model loaded: outputs=3 ...` if YOLOX is configured
- `[HandLM] Hand landmark model ready` if the landmark model is configured
- `gesture_classifier source=shm listening on`
- `gesture_controller ready. enabled=false`

Warnings to interpret separately:

- `[YoloxHand] PreRuntime load FAILED` with `CPU preprocess fallback needed`
  means model loading succeeded but DRP PreRuntime preprocessing did not.
- `Invalid parameter: crop_w=1920` means the PreRuntime input layout does not
  match the actual `640x480` camera frame. The detector may continue through
  CPU preprocessing, but this is not a valid PreRuntime configuration.
- `Unrecognised output layout` comes from `YoloDetector`, not
  `YoloxHandDetector`. It means pose output postprocessing did not recognize
  the deployed pose model layout.
- `pose stream stale > 3.0s` and repeated `GEST ... NONE` mean the classifier
  is not receiving usable fresh pose frames.

## 5. Verify deployed hand models

The hand landmark and YOLOX models are separate artifacts.

```bash
ls -l /home/root/ai_models/hand_landmark_drpai
ls -l /home/root/ai_models/yolox_hand
```

For each model directory, expect real files rather than broken symlinks:

```bash
find /home/root/ai_models/hand_landmark_drpai \
  /home/root/ai_models/yolox_hand -maxdepth 4 -type f

readlink -e /home/root/ai_models/hand_landmark_drpai/deploy.so
readlink -e /home/root/ai_models/hand_landmark_drpai/deploy.json
readlink -e /home/root/ai_models/hand_landmark_drpai/deploy.params

readlink -e /home/root/ai_models/yolox_hand/deploy.so
readlink -e /home/root/ai_models/yolox_hand/deploy.json
readlink -e /home/root/ai_models/yolox_hand/deploy.params
```

For the MERA2 YOLOX package, the board should contain the model's
`mera.plan`, `sub_0000__CPU_DRP_TVM/deploy.*`, and, for DRP PreRuntime,
the `preprocess/` directory. MERA1 output can use a flatter `deploy.*` layout,
but the runtime and preprocessing must match the built model package.

The YOLOX model used in this session has three `[1,6,H,W]` outputs:

```text
80x80, 40x40, 20x20
```

That layout is not a normal ROS topic; it is consumed directly inside
`YoloxHandDetector`.

## 6. Enable YOLOX debug diagnostics

Add or replace these values in `/etc/default/custom_xrce_agent`:

```ini
HAND_MODEL_YOLOX=/home/root/ai_models/yolox_hand
HAND_YOLOX_DEBUG=1
HAND_YOLOX_CONF=0.15
```

`HAND_YOLOX_DEBUG=1` enables throttled runtime diagnostics.
`HAND_YOLOX_CONF` sets a startup default, but hand view also can set it
through the UDP `conf_min` field.

Restart the agent:

```bash
systemctl restart custom_xrce_agent.service
sleep 8

journalctl -u custom_xrce_agent.service --since "30 seconds ago" --no-pager |
  grep -E 'YoloxHand.*(Init|PreRuntime|conf=|Model loaded)'
```

Expected for a successful load:

```text
[YoloxHand] conf=0.150 debug=1
[YoloxHand] Model loaded: outputs=3 out0_count=38400
  (channel-major [1,6,H,W] per scale) debug=1
```

The camera packet format alone is not sufficient validation. YOLOX must run
in hand view and inference must be enabled.

## 7. Enable hand view and inference

This command selects the hand-tilt demo and hand view, and sets a diagnostic
confidence threshold:

```bash
python3 -c 'import socket; socket.socket(socket.AF_INET,socket.SOCK_DGRAM).sendto(b"{\"demo_mode\":\"hand_tilt\",\"view_mode\":\"hand\",\"draw_skeleton\":true,\"conf_min\":0.15}",("127.0.0.1",50020))'
```

**This is not a detector-only switch.** The agent broadcasts the selected
demo mode to `qgc_track_bridge`; `demo-arbiter` maps `hand_tilt` to
`hand_attitude.service` and starts that controller. Selecting the mode does
not itself arm the aircraft or set `force_offboard=true`, but it does start a
PX4 setpoint-publishing control node. Do not send this command unless that
controller startup is intended, and keep props off.

The equivalent `/dev/udp` form is:

```bash
printf '%s' '{"demo_mode":"hand_tilt"}' > /dev/udp/127.0.0.1/50020
printf '%s' '{"view_mode":"hand"}'      > /dev/udp/127.0.0.1/50020
printf '%s' '{"conf_min":0.15}'         > /dev/udp/127.0.0.1/50020
```

Then inspect detector diagnostics:

```bash
journalctl -u custom_xrce_agent.service --since "30 seconds ago" --no-pager |
  grep -E 'YoloxHand.*(Pre ran|s[0-2] g=)'
```

Interpretation:

- `Pre ran=1` means DRP PreRuntime preprocessing ran successfully.
- `cpu_pp=1` means CPU preprocessing fallback ran.
- `s0`, `s1`, `s2` show the maximum values for each detection scale.
- `obj*cls` is the final confidence used by the YOLOX decoder.
- `boxes=0` means no decoded box reached the current threshold.
- `boxes=N` with `N > 0` means candidate boxes passed decoding and NMS.

Lower confidence can show whether the model is returning weak candidates:

```bash
python3 -c 'import socket; socket.socket(socket.AF_INET,socket.SOCK_DGRAM).sendto(b"{\"demo_mode\":\"hand_tilt\",\"view_mode\":\"hand\",\"draw_skeleton\":true,\"conf_min\":0.10}",("127.0.0.1",50020))'
```

Use 0.10 or lower only as a temporary bench diagnostic. Restore a tested
production threshold before flight.

## 8. Static-image test

The static-image script replaces captured camera frames with a known raw BGR
image after an agent restart:

```bash
cd /home/root
chmod +x test_hand_tilt_static.sh
./test_hand_tilt_static.sh /home/root/ai_models/img_tilt.bgr
```

Expected for the detector:

- agent startup reports YOLOX model loaded
- hand inference is enabled
- hand view is active
- diagnostic logs contain `YoloxHand` `boxes=N`
- the hand landmark model reports valid presence/keypoints

The static-image script tries to source both `/opt/ros/jazzy/setup.bash` and
board ROS workspaces under `set -u`. If it reports:

```text
AMENT_TRACE_SETUP_FILES: unbound variable
```

initialize that shell variable before sourcing:

```bash
export AMENT_TRACE_SETUP_FILES=""
source /opt/ros/jazzy/setup.bash
source /home/root/ros2_ws/install/setup.bash
```

The static script writes a 30-minute bench preflight pass-file. It is not
supposed to arm or publish motor commands, but it starts
`hand_attitude_controller_node`. Stop it with Ctrl-C after observation.

## 9. Live-camera test

Check for hand detections before starting the live controller:

```bash
python3 -c 'import socket; socket.socket(socket.AF_INET,socket.SOCK_DGRAM).sendto(b"{\"demo_mode\":\"hand_tilt\",\"view_mode\":\"hand\",\"draw_skeleton\":true,\"conf_min\":0.15}",("127.0.0.1",50020))'

journalctl -u custom_xrce_agent.service --since "30 seconds ago" --no-pager |
  grep -E 'YoloxHand.*(Pre ran|s[0-2] g=)'
```

This live test does not require starting `demo_hand_live.sh`. If
`boxes=0`, hold no hand or change lighting/model threshold: first verify
camera/static-image input, PreRuntime setup, and detector threshold.

## 10. Controller cleanup and live-demo warning

`demo_hand_live.sh` is a motor-capable attitude demo, not a harmless
diagnostic command. Its behavior includes:

- selecting `hand_tilt` and `hand` view
- sending `force_offboard=true`
- broadcasting a fresh heartbeat every 0.5 seconds
- writing a bench preflight pass-file
- stopping other demo/probe processes
- starting `hand_attitude_controller_node`
- allowing the operator to RC-arm into OFFBOARD

Do not use it while props are attached. Stop it with Ctrl-C. Then revoke the
agent permit and remove the temporary preflight pass-file:

```bash
python3 -c 'import socket; socket.socket(socket.AF_INET,socket.SOCK_DGRAM).sendto(b"{\"force_offboard\":false}",("127.0.0.1",50020))'
rm -f /run/hand_attitude/preflight_result.json
pkill -f hand_attitude_controller_node 2>/dev/null || true
```

Confirm no controller setpoint publisher is active before changing modes:

```bash
systemctl status --no-pager -l hand_attitude.service 2>/dev/null
systemctl status --no-pager -l px4-follower.service 2>/dev/null
systemctl status --no-pager -l ros2-gesture.service
```

Restore agent normal mode only after the bench:

```bash
python3 -c 'import socket; socket.socket(socket.AF_INET,socket.SOCK_DGRAM).sendto(b"{\"demo_mode\":\"normal\",\"view_mode\":\"person\",\"draw_skeleton\":false,\"force_offboard\":false}",("127.0.0.1",50020))'
```

## 11. Debug decision table

| Observation | Meaning | Next action |
|---|---|---|
| Agent active, `YoloxHand Model loaded` present | Runtime loaded the model layout | Enable hand view and debug; verify per-frame output |
| `PreRuntime load FAILED`, `cpu_pp=1` | Missing or incompatible `preprocess/` package | Deploy matching MERA2 preprocess assets |
| `crop_w=1920`, source is 640x480 | PreRuntime model layout mismatch | Rebuild or correct PreRuntime for 640x480 |
| `boxes=0`, `obj*cls < 0.15` | No candidate passed threshold | Try a bench-only lower threshold, then improve model/preprocessing |
| `boxes=N`, landmark presence positive | Detection and landmark path are working | Test static image, then live hand, then controller in disarmed state |
| `Unrecognised output layout` | Pose model output differs from `YoloDetector` parser | Inspect tensor counts/shapes; fix pose model or parser |
| `pose stream stale > 3.0s` | Gesture classifier is not receiving fresh pose SHM data | Investigate pose detector, `/rzv2h_pose`, and mode/view |
| Agent is restarting/core-dumping | Startup model or shared-library failure | Stop the restart loop and inspect the full current journal |
| ROS service `enabled=true` unexpectedly | Control is requested | Disable immediately and stop competing setpoint publishers |

## 12. Full state check

```bash
systemctl status --no-pager -l custom_xrce_agent.service
systemctl status --no-pager -l ros2-gesture.service
systemctl show -p ActiveState -p SubState -p NRestarts -p ExecMainStatus \
  custom_xrce_agent.service

journalctl -u custom_xrce_agent.service --since "5 minutes ago" --no-pager |
  grep -Ei 'Started|Main process exited|core-dump|terminate|YoloxHand|HandLM|SHM|error|failed'

journalctl -u ros2-gesture.service --since "5 minutes ago" --no-pager |
  grep -Ei 'Started|Main process exited|SHM queues opened|listening on|error|failed'

source /opt/ros/jazzy/setup.bash
source /home/root/ros2_ws/install/setup.bash
ros2 node list
ros2 topic info /perception/gestures --verbose
ros2 topic echo --once /gesture_controller/state
```

## Related source

- [Gesture launch package](../../src/renesas-robotics-platform/ca55/app/products/drone/ros/rzv2h_bringup_drone/)
- [Gesture classifier](../../src/renesas-robotics-platform/ca55/app/common/ros/sense/gesture_classifier/)
- [Gesture controller](../../src/renesas-robotics-platform/ca55/app/products/drone/ros/gesture_controller/)
- [Agent AI thread](../../src/renesas-robotics-platform/ca55/agent/ai/ai_thread.cpp)
- [YOLOX hand detector](../../src/renesas-robotics-platform/ca55/agent/ai/yolox_hand_detector.cpp)
- [YOLO pose detector](../../src/renesas-robotics-platform/ca55/agent/ai/yolo_detector.cpp)
- [Agent environment template](../../board/ca55/systemd/custom_xrce_agent.env)
- [Gesture service guide](./ROS2%20Gesture%20Service.md)
