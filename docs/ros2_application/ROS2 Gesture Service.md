# ROS 2 Gesture Service

This guide describes `ros2-gesture.service` on the CA55 Linux system. It covers
the ROS 2 gesture-classification path, its relationship to the XRCE agent and
DRP-AI models, and how it differs from the hand-attitude demo in
[hand-attitude-offboard-demo.md](../hand-attitude-offboard-demo.md).
For perception-only person-pose and hand-landmark test steps using ROS 2 and
stock QGC, see [Person and Hand Demo Test](./Person%20and%20Hand%20Demo%20Test.md).

> **Safety:** ROS 2 control nodes can publish PX4 OFFBOARD setpoints. Use the
> bench/flight safety procedure for the selected demo, keep the RC kill switch
> available, and never attach propellers during bench testing.

## What the service starts

[`ros2-gesture.service`](../../board/ca55/systemd/ros2-gesture.service) sources
ROS 2 Jazzy and the board workspace, then runs:

```bash
ros2 launch rzv2h_bringup_drone gesture.launch.py \
  classifier:=true bridge:=false pose_source:=shm
```

The launch file starts:

- `gesture_controller`: consumes classified gesture observations and PX4 state;
  publishes control messages to PX4.
- `gesture_classifier`: reads pose and hand-keypoint frames from POSIX shared
  memory, classifies observations, publishes `/perception/gestures`, and makes
  SHM hand landmarks available as `/perception/hand_landmarks`.

With `bridge:=false`, the launch does **not** start `pose_bridge_node` or
`hand_bridge_node`. The classifier does not subscribe to camera images and does
not perform AI inference itself.

### Data flow

```text
Camera → CustomXRCEAgent / DRP-AI inference
             ├─ pose frames → /rzv2h_pose ─┐
             └─ hand frames → /rzv2h_hand ─┴→ gesture_classifier
                                              ├→ /perception/gestures
                                              ├→ /perception/hand_landmarks
                                              └→ UDP gesture overlay (optional)
                                                       ↓
                                                gesture_controller
                                          PX4 state subscriptions and
                                          /fmu/in/* control publications
```

The shared-memory queue ABI and names are defined in
[`pose_shm.hpp`](../../src/renesas-robotics-platform/ca55/agent/include/rzv2h_shm/pose_shm.hpp).
The agent writes frames in
[`ai_thread.cpp`](../../src/renesas-robotics-platform/ca55/agent/ai/ai_thread.cpp);
the classifier consumes them in
[`classifier_node.cpp`](../../src/renesas-robotics-platform/ca55/app/common/ros/sense/gesture_classifier/src/classifier_node.cpp).
Pose frames contain person detections and COCO-17 body keypoints. Hand frames,
when produced, contain 21 hand landmarks.

Principal ROS interfaces:

| Interface | Role |
|---|---|
| `/perception/gestures` (`rzv2h_hri_msgs/msg/GestureObservation`) | Classifier output: gesture observation, track ID, confidence, body part, and debounce/hold information. |
| `/perception/hand_landmarks` (`rzv2h_human_pose_msgs/msg/HandKeypoints2D`) | SHM hand-inference output: 21 MediaPipe-format landmarks in camera pixel coordinates. Configurable with `topic_hand_out`. |
| `/active_track/locked_track_id` (`std_msgs/msg/UInt32`) | Target lock input used by the classifier for lock-gated observations. |
| `/fmu/out/vehicle_status`, `/fmu/out/vehicle_local_position`, `/fmu/out/vehicle_attitude` | PX4 state inputs consumed by the gesture controller. |
| `/fmu/in/offboard_control_mode`, `/fmu/in/trajectory_setpoint`, `/fmu/in/vehicle_command` | PX4 control outputs from the controller. |
| `/gesture_controller/state` (`drone_gesture_msgs/msg/GestureControllerState`) | Controller status output. |

The exact action mapping, gesture enable list, confidence gates, and
consecutive-frame debounce settings are in
[`gesture_classifier.yaml`](../../src/renesas-robotics-platform/ca55/app/common/ros/sense/gesture_classifier/config/gesture_classifier.yaml)
and
[`gesture_controller.yaml`](../../src/renesas-robotics-platform/ca55/app/products/drone/ros/gesture_controller/config/gesture_controller.yaml).

## Models and inference configuration

The classifier is rule-based ROS 2 software; the camera inference model runs in
the XRCE agent. For the current gesture pipeline:

- **Required for body-pose gestures:** the agent's **YOLOv8s-pose** DRP-AI
  model. It provides person detections and 17 COCO body keypoints, which the
  classifier uses to recognize arm/body poses.
- **Configured agent default:** `AI_MODEL=/home/root/ai_models/yolov8s_pose_wo_post`.
  The product model package is
  [`models/yolov8s_pose_wo_post/v1.0.0/`](../../src/renesas-robotics-platform/models/yolov8s_pose_wo_post/v1.0.0/);
  its README documents the compiled model layout and input/output purpose.
- **Fallback:** `AI_MODEL_FALLBACK=/home/root/ai_models/yolov8n` is detection
  only. If the agent falls back to this model, it can still produce object
  detections, but it does not provide pose keypoints required for body-pose
  gesture classification.
- **Optional hand landmarks:** `HAND_MODEL` enables the agent's separate
  21-keypoint hand landmark model. `HAND_MODEL_YOLOX` optionally enables a
  YOLOX hand-box detector used in the agent's hand-view path. These variables
  are read by the agent in `ai_thread.cpp`. The hand decoder accepts either
  direct `[1,21,3]` landmarks or 21-channel `[1,21,H,W]` heatmaps; the deployed
  hand model emits `[1,21,64,64]`.
- The pose decoder identifies raw TVM outputs by tensor shape, not output
  ordering. It supports the combined 6-output pose layout, the separate
  bbox/class/keypoint 9-output layout used by the current MERA2 artifact, and
  the 1-output fully-decoded pose layout. The board's existing pose model does
  not need replacement for this decoder fix.
- `HAND_YOLOX_CONF` is the hand-box threshold used by default (0.15 in the
  product environment). A QGC `conf_min` control message overrides it at
  runtime. If the YOLOX PreRuntime rejects the camera frame dimensions, the
  agent disables that preprocessor and uses its CPU preprocessing fallback.

**Model deployment note:** the checked-in
[`custom_xrce_agent.env`](../../board/ca55/systemd/custom_xrce_agent.env)
sets paths for the pose and hand models. Those model directories must already
be installed on the board; an ONNX training/export file alone is not a
deployable DRP-AI runtime model. If the optional hand artifacts are missing or
incompatible, the agent logs the load failure and hand-view landmarks will not
be available; body-pose inference remains independent.

The agent's runtime mode also matters: its inference worker skips inference in
`normal` demo mode. Starting `ros2-gesture.service` does not itself select an
agent demo mode or load any model. Confirm the agent has selected an inference
mode and that its startup log reports model load success before diagnosing
gesture classification.

The ROS classifier does not need `HAND_MODEL` to classify body poses from
YOLOv8s-pose keypoints. It can also consume hand-keypoint frames from shared
memory when the agent has hand inference enabled.

## Controller enablement and demo arbitration

Starting `ros2-gesture.service` starts the ROS nodes, but the
`gesture_controller` logs `enabled=false` and does not publish control
setpoints until its `/gesture_controller/set_mode` service is called with
`enable: true`. That request also sets velocity limits and `dry_run`. With
`dry_run: true`, the controller publishes a heartbeat but zeroes commanded
velocities. Its default config has `dry_run: false`; treat enabling it as a
control action, not a harmless startup check.

There is an important integration limitation in the current repository:

- The agent skips inference while its demo mode is `normal`.
- `demo-arbiter.sh` only maps `hand_tilt` to `hand_attitude` and `active_track`
  to ActiveTrack plus `px4-follower`. It does not define a separate mode for
  `ros2-gesture.service`.
- Therefore, selecting an existing non-normal demo mode to make agent
  inference run can start another controller stack. Before enabling
  `gesture_controller`, establish a tested mode/service arrangement that
  supplies inference while ensuring no other PX4 setpoint controller is
  active. The current unit definitions do not provide that arbitration
  automatically.

Use the props-off bench procedure and verify the active service set before
requesting controller enablement. To explicitly leave the ROS gesture
controller disabled:

```bash
ros2 service call /gesture_controller/set_mode \
  drone_gesture_msgs/srv/SetGestureMode \
  "{enable: false, max_vx_mps: 0.0, max_vy_mps: 0.0, max_vz_mps: 0.0, max_yaw_rate_rps: 0.0, dry_run: true}"
```

## Environment and dependencies

### Environment set by `ros2-gesture.service`

| Variable / setup | Value or purpose |
|---|---|
| `HOME` | `/home/root` |
| `ROS_LOG_DIR` | `/home/root/.ros/log` |
| `ROS_DOMAIN_ID` | `0`; must match the other board ROS 2 processes. |
| `FASTDDS_DEFAULT_PROFILES_FILE` | `/home/root/fastdds_lo.xml`, the board Fast DDS profile. |
| `LD_LIBRARY_PATH` | `/home/root/ros2_ws/install/lib`, where the workspace's custom message libraries are installed. |
| ROS setup scripts | `/opt/ros/jazzy/setup.bash` and `/home/root/ros2_ws/install/setup.bash` are sourced before launch. |
| `CPUAffinity` | Cores 0 and 1 for the ROS gesture process. |

### XRCE agent SHM drop-in

[`ros2-gesture-shm.conf`](../../board/ca55/systemd/custom_xrce_agent.service.d/ros2-gesture-shm.conf)
is required by the service's startup guard. It adds:

- `Wants=ros2-gesture.service` to the XRCE agent unit, so an agent start (also
  after a restart) requests the gesture service.
- `RZV_SHM_REQUIRED=1` to the agent environment. If the agent cannot initialize
  the pose/hand shared-memory queues, it exits instead of silently running
  without the configured SHM consumer.

The service also uses `BindsTo=custom_xrce_agent.service` and
`PartOf=custom_xrce_agent.service`. It stops when the agent stops and follows
explicit agent restarts. On failure it restarts after five seconds.

### Agent camera/model variables

These are configured for **`custom_xrce_agent.service`**, not by
`ros2-gesture.service`. Current checked-in defaults include:

```ini
AI_CAMERA=/dev/video0
CAM_WIDTH=640
CAM_HEIGHT=480
CAM_FPS=30
AI_MODEL=/home/root/ai_models/yolov8s_pose_wo_post
AI_MODEL_FALLBACK=/home/root/ai_models/yolov8n
TVM_NUM_THREADS=1
```

Optional hand-model settings, if a compatible deployed model is available:

```ini
HAND_MODEL=/path/to/deployed/hand-landmark-model
HAND_MODEL_YOLOX=/path/to/deployed/yolox-hand-model
```

Do not set these example paths without deploying the corresponding model
artifacts. `HAND_MODEL_YOLOX` is optional; the agent has a wrist-crop route for
hand-landmark inference when YOLOX hand detection is not loaded.

## Difference from the hand-attitude demo

The service is **not** the same pipeline as the hand-tilt demo described in
[hand-attitude-offboard-demo.md](../hand-attitude-offboard-demo.md).

| | `ros2-gesture.service` | Hand-attitude OFFBOARD demo |
|---|---|---|
| Main ROS executable(s) | `gesture_classifier` and `gesture_controller`, launched by `gesture.launch.py`. | `hand_attitude_controller_node`, started by `hand_attitude.service` and `hand_attitude_run.sh`. |
| Input and interpretation | Classifies body/hand observations into named gesture observations, then maps them to controller intent. | Uses hand landmarks to estimate hand tilt and mirror it as drone roll, with configured thrust/neutral behavior. |
| Model path | Agent YOLOv8s-pose supplies body keypoints; separate hand-landmark inference is optional and disabled by the checked-in environment. | The demo guide expects live AI camera/hand input; it is a separate controller/service setup and does not launch `gesture_classifier`. |
| Setup services | Requires `custom_xrce_agent` plus the SHM drop-in; starts the ROS gesture pipeline. | Guide lists `custom_xrce_agent`, `qgc_track_bridge`, `hand_attitude_preflight`, and `hand_attitude`; it disables ActiveTrack. |
| PX4 output intent | Gesture-driven controller output via PX4 OFFBOARD topics. | Hand-tilt roll/attitude and thrust behavior for the bench demo. |

The `hand-attitude-offboard-demo.md` guide does not instruct users to start
`ros2-gesture.service`. Treat the two as separate control applications.
Avoid running multiple independent PX4 setpoint controllers at once; choose
one intended control stack and verify other setpoint-publishing services are
stopped before enabling control.

## Install, start, and verify

The ROS deploy script's default service list includes `ros2-gesture.service`.
Build the **aarch64 board ROS workspace** and deploy it using the repository's
documented deployment process before starting the service. Then, on the board:

```bash
sudo systemctl daemon-reload
sudo systemctl enable --now custom_xrce_agent.service
sudo systemctl enable --now ros2-gesture.service

systemctl status custom_xrce_agent.service ros2-gesture.service
journalctl -u ros2-gesture.service -b --no-pager
journalctl -u custom_xrce_agent.service -b --no-pager \
  | grep -E 'AI model:|model ready|model failed|SHM queues ready|Camera'
```

Confirm nodes and interfaces after sourcing ROS:

```bash
source /opt/ros/jazzy/setup.bash
source /home/root/ros2_ws/install/setup.bash

ros2 node list
ros2 topic list -t
ros2 topic hz /perception/gestures
ros2 topic echo --once /perception/gestures
```

The classifier logs when it opens `/rzv2h_pose` and `/rzv2h_hand`. If the SHM
drop-in is absent, `ExecStartPre` deliberately fails. If the queues remain
unavailable, the classifier reports that it is waiting and exits after its
retry window so systemd can restart it.

For the command-by-command board debug sequence used with YOLOX hand
inference, model installation, shared-memory startup, static-image testing,
and live-camera testing, see
[Gesture YOLOX Debug Session](./Gesture%20YOLOX%20Debug%20Session.md).

The controller should initially report `enabled=false`. The controller service
definition is `/gesture_controller/set_mode`; do not call it with
`enable: true` until the intended demo mode is selected and competing PX4
setpoint publishers are stopped.

For ROS package build and deploy source, see
[`board/ca55/deploy_ros.sh`](../../board/ca55/deploy_ros.sh),
[`tools/cross_build_ros.sh`](../../src/renesas-robotics-platform/tools/cross_build_ros.sh),
and the product package roots:

- [`gesture_classifier`](../../src/renesas-robotics-platform/ca55/app/common/ros/sense/gesture_classifier/)
- [`gesture_bridge`](../../src/renesas-robotics-platform/ca55/app/common/ros/sense/gesture_bridge/) (UDP mode; not launched by this service)
- [`rzv2h_shm`](../../src/renesas-robotics-platform/ca55/app/common/ros/sense/rzv2h_shm/)
- [`gesture_controller`](../../src/renesas-robotics-platform/ca55/app/products/drone/ros/gesture_controller/)
- [`rzv2h_bringup_drone`](../../src/renesas-robotics-platform/ca55/app/products/drone/ros/rzv2h_bringup_drone/)
