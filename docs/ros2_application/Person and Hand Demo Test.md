# Person and Hand Demo Test

This procedure checks the CA55 camera inference pipeline in both person-pose
and hand-landmark views using stock QGC for video and PX4 state, plus board-side
ROS 2 and UDP commands for the RZ/V2H-specific demo controls. It tests perception
only; it does not require arming PX4 or enabling a controller.

> **Bench safety:** remove the propellers. Keep the vehicle disarmed, leave
> `force_offboard` off, and do not enable `/gesture_controller/set_mode`.
> Selecting a non-normal demo can cause optional demo-arbitration services to
> start. If that happens, return the agent to `normal` and stop the test.

## What is being tested

The XRCE agent owns the camera and DRP-AI inference. The ROS classifier reads
pose and hand frames from shared memory:

- **Person view** runs the YOLOv8s-pose model and produces person boxes plus
  COCO-17 body keypoints. The classifier consumes these frames internally and
  publishes gesture observations when its rules/debounce produce one. The
  SHM-mode service does not publish a raw `/perception/poses` topic.
- **Hand view** runs the YOLOX hand-box and hand-landmark models. The
  classifier publishes the decoded 21-point hand landmarks on
  `/perception/hand_landmarks`.
- **Demo mode `normal` skips inference.** For these tests, use the non-normal
  `active_track` demo mode and switch `view_mode` between `person` and `hand`.
The UDP demo-mode value may trigger the board's demo-arbitration services;
the procedure does not intentionally enable a PX4 controller.

The expected board model directories are:

```text
AI_MODEL=/home/root/ai_models/yolov8s_pose_wo_post
HAND_MODEL_YOLOX=/home/root/ai_models/yolox_hand
HAND_MODEL=/home/root/ai_models/hand_landmark_drpai
```

Stock QGC does not show AI demo mode, view mode, skeleton, or confidence
controls. Those are XRCE-agent controls over local UDP port 50020. Hand testing
uses `conf_min:0.15`; a value of 0.50 can suppress otherwise valid hand boxes.
Person testing can use `conf_min:0.50`.

The corresponding UDP telemetry is received on port 50021. PX4 flight modes in
the stock QGC screen are MAVLink modes and do **not** select the RZ/V2H camera
view or enable DRP-AI inference.

## 1. Check board services and model configuration

SSH to the board and inspect the services and model paths:

```bash
systemctl is-active custom_xrce_agent.service ros2-gesture.service
systemctl is-active active-track.service px4-follower.service hand_attitude.service || true
grep -E '^(AI_MODEL|HAND_MODEL|HAND_MODEL_YOLOX|HAND_YOLOX_CONF|HAND_YOLOX_DEBUG|VIEW_MODE)=' \
  /etc/default/custom_xrce_agent
```

Expected:

- `custom_xrce_agent.service` and `ros2-gesture.service` are active.
- The gesture controller reports `enabled=false`.
- The optional ActiveTrack, follower, and hand-attitude control services are
  inactive for this perception-only test.
- `AI_MODEL`, `HAND_MODEL_YOLOX`, and `HAND_MODEL` point to the model
  directories shown above.

If a model path is missing or a service is unexpectedly active, stop and
resolve that before continuing. Do not arm the aircraft.

Follow the QGC video setup in [QGC video streaming setup](../QGC_VIDEO_STREAMING_SETUP.md)
and confirm the camera stream is visible before interpreting inference results.

## 2. Start ROS-side observation

On the board, source the ROS environment:

```bash
source /opt/ros/jazzy/setup.bash
source /home/root/ros2_ws/install/setup.bash

ros2 node list
ros2 topic list -t | grep -E '/perception/(gestures|hand_landmarks)'
ros2 topic info /perception/hand_landmarks
```

The expected hand topic type is
`rzv2h_human_pose_msgs/msg/HandKeypoints2D`, with one publisher named
`gesture_classifier`. In SHM mode, the classifier's startup logs should say it
opened `/rzv2h_pose` and `/rzv2h_hand`.

In separate board terminals, follow the agent and classifier logs:

```bash
journalctl -fu custom_xrce_agent.service
```

```bash
journalctl -fu ros2-gesture.service
```

The controller should continue to report `enabled=false`. In person view, a
stale-pose warning means no usable person frames have reached the classifier
recently; check the agent mode, pose-model startup logs, and detections in the
stock QGC video. In hand view, a stale-pose warning is expected because the person
pipeline is not running.

## 3. Test person-pose inference

### Send the person-mode control from the board

1. Send the person preset over the board-local UDP control socket:

```bash
python3 - <<'PY'
import socket, json
payload = {
    "demo_mode": "active_track",
    "view_mode": "person",
    "conf_min": 0.50,
    "draw_skeleton": True,
}
socket.socket(socket.AF_INET, socket.SOCK_DGRAM).sendto(
    json.dumps(payload).encode(), ("127.0.0.1", 50020))
PY
```

2. Wait a few seconds, then receive the agent telemetry echo:

```bash
python3 - <<'PY'
import socket
rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
rx.bind(("127.0.0.1", 50021))
rx.settimeout(5)
print(rx.recvfrom(4096)[0].decode())
PY
```

3. Confirm `active-track.service`, `px4-follower.service`, and
   `hand_attitude.service` remain inactive if perception-only operation is
   intended. Sending `demo_mode:"active_track"` can trigger demo arbitration
   on a system that has `qgc_track_bridge`; stop only the unrelated control
   services after setting the agent mode if their startup is not wanted.
4. Stand where the camera can see a person and move one arm into and out of
   view.
5. Confirm the telemetry echo reports:
   - `demo_mode: "active_track"`
   - `view_mode: "person"`
   - `infer_pose_ms` greater than zero
   - `infer_hand_ms` equal to zero (the person view does not run hand inference)
6. Confirm the stock QGC video shows a person box and, when keypoints are visible, the
   body skeleton.

### With ROS 2

Watch gesture observations while presenting a pose recognized by the current
classifier rules:

```bash
ros2 topic echo /perception/gestures
```

The classifier can also log `GEST` observations. A person can be detected and
pose inference can be healthy without producing a gesture message: the pose
must meet the configured gesture rules and debounce thresholds. Verify
`infer_pose_ms` from UDP 50021 and check the classifier logs rather than treating an
empty gesture topic alone as an inference failure.

There is no raw `/perception/poses` publisher in this service's SHM path; the
classifier consumes person frames directly from `/rzv2h_pose`.

## 4. Test hand-landmark inference

### Send the hand-mode control from the board

1. Send the hand preset over UDP:

```bash
python3 - <<'PY'
import socket, json
payload = {
    "demo_mode": "active_track",
    "view_mode": "hand",
    "conf_min": 0.15,
    "draw_skeleton": True,
}
socket.socket(socket.AF_INET, socket.SOCK_DGRAM).sendto(
    json.dumps(payload).encode(), ("127.0.0.1", 50020))
PY
```

2. Confirm the optional PX4 controller services listed above remain inactive.
   If `demo-arbiter` starts a control service, stop the test and return the
   agent to `normal` before continuing.
3. Show an open hand clearly to the camera, palm toward the camera, then move
   it slowly through the frame.
4. Receive one telemetry frame:

```bash
python3 - <<'PY'
import socket
rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
rx.bind(("127.0.0.1", 50021))
rx.settimeout(5)
print(rx.recvfrom(4096)[0].decode())
PY
```

5. Confirm the telemetry reports:
   - `demo_mode: "active_track"`
   - `view_mode: "hand"`
   - `infer_pose_ms` equal to zero
   - `infer_hand_ms` greater than zero
6. Confirm the hand box/21-point hand skeleton appears in the stock QGC video when
   `draw_skeleton` is enabled.

### With ROS 2

Run this in another board terminal and hold a hand in view:

```bash
ros2 topic echo --once \
  --qos-reliability best_effort \
  --qos-durability volatile \
  /perception/hand_landmarks
```

The message should contain 21 keypoints in camera pixel coordinates, with
`keypoint_format` set to the MediaPipe-21 format. For a sustained stream:

```bash
ros2 topic hz /perception/hand_landmarks
```

This topic is volatile and only publishes when the hand pipeline produces
landmarks. Start the echo before presenting the hand; it will time out if no
hand is detected.

## 5. Return to safe idle

After both tests, send the safe normal-mode command:

```bash
python3 - <<'PY'
import socket
socket.socket(socket.AF_INET, socket.SOCK_DGRAM).sendto(
    b'{"demo_mode":"normal"}', ("127.0.0.1", 50020))
PY
```

Confirm telemetry shows `demo_mode: "normal"` and both inference times are
zero. If any controller/arbitration service started during testing, confirm it
has stopped and the gesture controller remains disabled:

```bash
systemctl is-active custom_xrce_agent.service ros2-gesture.service
systemctl is-active active-track.service px4-follower.service hand_attitude.service || true
```

Do not enable a controller or arm the aircraft as part of these perception
tests. For a separate, controlled flight-control procedure, consult the
[ROS 2 Gesture Service guide](./ROS2%20Gesture%20Service.md) and
[hand-attitude demo guide](../hand-attitude-offboard-demo.md).

## Troubleshooting

| Symptom | Check |
|---|---|
| Both inference times remain zero | The agent may still be in `normal`. Send `{"demo_mode":"active_track"}` to UDP 50020; changing `view_mode` by itself does not start inference. |
| Person view has no keypoints | Confirm `AI_MODEL` is the YOLOv8s-pose model, not the detection-only fallback. Check agent logs for `Pose model detected` and `DRP-AI model ready`. |
| Hand view has no landmarks | Confirm both hand model paths are set and the logs show YOLOX and HandLM model initialization. Send `conf_min:0.15` and ensure the camera sees the hand clearly. |
| Telemetry shows hand inference but ROS echo times out | Check that `ros2-gesture.service` is active, the classifier opened `/rzv2h_hand`, and `gesture_classifier` is the publisher for `/perception/hand_landmarks`. |
| Person inference is nonzero but no gesture is published | Inference and gesture classification are separate; the person's pose must satisfy an enabled rule and its debounce settings. See `gesture_classifier.yaml`. |
| Video works but skeleton does not appear | Send `{"draw_skeleton":true}` to UDP 50020 and ensure `view_mode` matches the skeleton being tested. |
