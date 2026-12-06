## Overview

The CA55 runs Linux with ROS 2 Jazzy. ROS 2 is the application and messaging layer: each **node** is a running program, and nodes exchange typed messages on named **topics** using DDS. A node **publishes** a message to a topic; any node that **subscribes** to that topic receives it. Services provide request/response operations, such as selecting a track or enabling a follower.

The CA55 application source is primarily in the pinned platform submodule at `ca55/app/`. The board-specific deployment and Linux service files are in `board/ca55/`. The relationship is:

```text
USB/UVC camera
    ↓ V4L2 frames
CustomXRCEAgent camera + DRP-AI pipeline
    ├── UDP detections → ROS detection bridge → ActiveTrack → selected target
    ├── shared-memory pose/hand data → gesture classifier → gesture observations
    └── encoded video → QGroundControl (not a ROS image topic)

ROS target / PX4 state / gestures
    ↓
px4_follower or gesture_controller
    ↓ /fmu/in/* topics over XRCE-DDS
PX4 on CR8
```

The XRCE agent also connects CA55 ROS 2/DDS to PX4’s uXRCE-DDS client on CR8 through OpenAMP/RPMsg.

## ROS 2 topics and nodes

The principal nodes in the current application include:

- `detection_bridge`: converts the agent’s UDP detection packets into a ROS topic.
- `active_track_tracker`: assigns and maintains track IDs.
- `active_track_selector`: selects which tracked object is the target.
- `gesture_classifier`: turns pose/keypoint input into gesture observations.
- `px4_follower`: uses a selected target and PX4 state to publish OFFBOARD setpoints.
- `gesture_controller`: maps recognized gestures to PX4 actions/setpoints.
- `qgc_track_bridge` and `rec_trigger`: provide QGC target-selection integration and arm-gated recording support.

A node’s topic is not necessarily a direct connection to just one other node. For example, multiple nodes can publish to or subscribe to the same topic. Topic types and QoS must also be compatible; the PX4 follower uses reliable publishers for `/fmu/in/*` and best-effort subscriptions for PX4 state outputs.

### Main topics and expected data

| Topic | Direction and purpose | Expected data |
|---|---|---|
| `/active_track/detections` | Agent detections → `detection_bridge` → tracker | `Detection2DArray`: frame dimensions plus an array of class IDs, confidences, and pixel bounding boxes. |
| `/active_track/tracks` | Tracker → selector | `Track2DArray`: tracked detections with track IDs, bounding boxes, normalized center offsets, estimated pixel velocity, age, and predicted/lost state. |
| `/active_track/target` | Selector → follower | One selected `Track2D`. Track ID `0` represents an invalid/lost target. |
| `/active_track/locked_track_id` | Selector → gesture classifier and QGC integration | `std_msgs/UInt32` identifying the selected track. |
| `/perception/gestures` | Classifier → follower and gesture controller | `GestureObservation`: track ID, observation code/label, body part, confidence, and hold-frame count. This represents an observed gesture; the product controller decides what action it means. |
| `/fmu/out/vehicle_status` | PX4 → CA55 nodes | PX4 arming and vehicle status. |
| `/fmu/out/vehicle_local_position` | PX4 → follower/controller | Local position, velocity, altitude, and validity information used for control and gating. |
| `/fmu/out/vehicle_attitude` | PX4 → follower/controller | Vehicle attitude used by the control logic. |
| `/fmu/in/offboard_control_mode` | CA55 controllers → PX4 | OFFBOARD heartbeat/control-mode declaration. |
| `/fmu/in/trajectory_setpoint` | CA55 controllers → PX4 | Position/velocity/acceleration/yaw setpoint message; the follower principally commands velocity and yaw behavior. |
| `/fmu/in/vehicle_command` | CA55 control and QGC integration → PX4 | PX4 vehicle commands, including commands issued by gesture/QGC-related paths. |
| `/gesture_controller/state` | Gesture controller → monitoring clients | Controller state/status message. |

The follower also exposes `/px4_follower/set_follow_enable`, whose request includes `enable`, optional desired distance/height, and `capture_distance`; the latter asks it to snapshot the measured target distance at engagement.

The exact topic list varies with which services are running. For example, the older sample in `ROS2 and Services.md` is a snapshot, not a complete authoritative list of all current configurations.

## Camera capture and how ROS uses it

**ROS topics do not start or configure camera capture.** The CustomXRCEAgent owns the camera pipeline; systemd starts the agent, and the agent starts its AI camera thread when it has a QGC destination configured. The running thread continuously captures and processes frames. ROS nodes consume its results; they do not request individual frames.

The current board defaults are in `custom_xrce_agent.env`:

- `AI_CAMERA=/dev/video0`
- `CAM_WIDTH=640`, `CAM_HEIGHT=480`, `CAM_FPS=30`
- `AI_MODEL=/home/root/ai_models/yolov8s_pose_wo_post`
- `AI_MODEL_FALLBACK=/home/root/ai_models/yolov8n`

`CameraCapture` opens the configured device via V4L2, tries MJPEG and falls back to YUYV, requests the frame rate, and uses memory-mapped streaming buffers. The camera frames are decoded to BGR for inference. The agent’s `AI thread` separates frame capture/streaming from inference so a slow inference cycle does not directly block capture.

The results reach ROS 2 through these paths:

1. **ActiveTrack detections:** agent sends detection packets over local UDP port `50010`; `detection_bridge_node.cpp` publishes `/active_track/detections`. The tracker and selector then publish `/active_track/tracks` and `/active_track/target`.
2. **Gestures:** the agent writes pose and hand data to shared memory as well as supporting UDP bridge paths. The current `ros2-gesture.service` launches the classifier with `pose_source:=shm` and `bridge:=false`; it therefore uses the shared-memory fast path rather than requiring `/perception/poses` and `/perception/hand_landmarks` topics. Those topics are relevant when the UDP bridge nodes are enabled.
3. **Video:** the agent encodes and streams video to QGroundControl, configured for UDP port `5600`. That video stream is separate from ROS 2; the normal pipeline does **not** publish `/camera/image_raw`.

There is also a standalone detector implementation. Its camera/model parameters are in `active_track.yaml`. The normal systemd ActiveTrack service uses `detection_bridge_node` and agent-produced detections; the standalone `detector_node` is an alternative, not the normal camera owner in that service.

## Linux services

The main service definitions are in `board/ca55/systemd/`.

| Service | Role |
|---|---|
| `custom_xrce_agent.service` | Starts the CustomXRCEAgent early in boot. It bridges PX4/ROS traffic and, when configured, runs camera inference and video streaming. Its environment file supplies camera, model, and stream settings. |
| `active-track.service` | Starts the detection bridge, tracker, selector, QGC track bridge, and recording trigger. Requires the agent and restarts the group if one child exits. |
| `px4-follower.service` | Starts the person/target follower node. It requires ActiveTrack, consumes its selected target and PX4 state, and publishes OFFBOARD setpoints. |
| `px4-follower-enable.service` | Runs the enable/gating helper that monitors flight/target conditions and requests follower engagement when its configured gates pass. |
| `ros2-gesture.service` | Launches the gesture classifier and gesture controller using shared-memory pose input. It is tied to the agent lifecycle and requires the SHM systemd drop-in. |
| `demo-arbiter.path` / `demo-arbiter.service` | Watches the selected demo mode and starts/stops the associated setpoint-publisher stack so conflicting control modes are not active together. |
| `cpu-performance.service` | Requests the CA55 performance CPU governor to reduce DVFS-related timing variation. |
| `udhcpc-wlu1.service` | Starts DHCP for the `wlu1` Wi-Fi interface. |

The agent’s `.service.d` drop-ins configure Fast DDS, CPU affinity, and optional gesture shared-memory lifecycle behavior. `active-track.service` and `px4-follower.service` explicitly conflict with the hand-attitude control service because both control stacks must not publish competing setpoints.

## CA55 application dependencies

The main software/runtime dependencies are:

- **Linux/Yocto on CA55**, with systemd, a working UVC/V4L2 camera device (normally `/dev/video0`), and the required device permissions.
- **ROS 2 Jazzy**, including `rclcpp`, `rclpy` for launch/helpers, `ros2launch`, and the ament build/runtime infrastructure.
- **Fast DDS / ROS middleware configuration**, using the board’s `fastdds_lo.xml` profile and `ROS_DOMAIN_ID=0`.
- **Micro XRCE-DDS Agent/client and PX4 `px4_msgs`**, for CA55↔CR8 topic exchange. The agent side also depends on the platform’s OpenAMP/RPMsg integration.
- **Renesas DRP-AI TVM runtime and model files**, including the configured YOLO pose/detection models. The drone agent build preset links DRP-AI runtime libraries.
- **GStreamer**, its app/video/base components, and **JPEG/libjpeg** support for encoded video and camera decoding.
- **Python 3** for ROS launch files, board helpers, and service scripts.
- **Cross-build environment:** the Poky aarch64 SDK/toolchain for board ROS 2 and agent builds. The product manifest is `products/drone.yaml`; the board agent toolchain file is `cross.cmake`.

The ROS packages additionally use the project’s custom message packages (`rzv2h_perception_2d_msgs`, `rzv2h_human_pose_msgs`, `rzv2h_hri_msgs`, and `drone_gesture_msgs`) plus the vendored `px4_msgs`.

## CA55 file and package map

ROS package directories contain a `package.xml` (package metadata/dependencies) and `CMakeLists.txt` (build/install rules); their optional `launch/`, `config/`, `scripts/`, `test/`, and `msg/` directories serve the roles described below.

| Package/files | Summary |
|---|---|
| `active_track_detector/` | `detection_bridge_node.cpp` receives agent UDP detections and publishes ROS detections. `detector_node.cpp` is the alternative standalone camera detector; `detector.launch.py` launches the detector. |
| `active_track_tracker/` | `tracker_node.cpp` associates detections across frames and publishes tracks; `kalman_track.hpp` holds tracking/filter support. |
| `active_track_selector/` | `selector_node.cpp` chooses the target, publishes the selected target and locked ID, and supports runtime target selection. |
| `rzv2h_perception_2d_msgs/` | `Detection2D(.msg)` and `Detection2DArray(.msg)` define detection input; `Track2D(.msg)` and `Track2DArray(.msg)` define tracked output; `SetTrack2DSelection.srv` defines the selector request. |
| `gesture_bridge/` | `pose_bridge_node.cpp` and `hand_bridge_node.cpp` convert agent UDP pose/hand packets into ROS topics. These bridge nodes are optional in the current SHM service configuration. |
| `gesture_classifier/` | `classifier_node.cpp` classifies pose/hand observations; `gesture_classifier.yaml` configures topic names, thresholds, enabled gestures, and debounce; its launch file configures its input source. |
| `rzv2h_human_pose_msgs/` and `rzv2h_hri_msgs/` | Define keypoints/pose and gesture-observation message structures consumed and published by the gesture pipeline. |
| `rzv2h_shm/` | Shared-memory interface used by the agent and gesture consumers for the low-latency pose/hand path. |
| `px4_follower/` | `follower_node.cpp/.hpp` implements target-following state/control logic; `camera_model.hpp` and shared `rzv2h_follow_core` provide geometry/guidance; `px4_follower.yaml` contains camera calibration, target geometry, controller gains and safety gates; `SetFollowEnable.srv` and `engage_centering.py` support engagement. |
| `gesture_controller/` | `controller_node.cpp/.hpp` maps gesture observations and PX4 state to control commands; its YAML config sets thresholds, velocity limits, and indoor/safety modes. |
| `qgc_track_bridge/` | `bridge_node.cpp` connects QGC target selection/control integration to ROS/PX4; `rec_trigger_node.cpp` follows PX4 armed-state changes for recording; launch and tools provide startup and click-lock helpers. |
| `hand_attitude_controller/` | Separate hand-tilt/hand-attitude control path with controller state machine, parameters, preflight scripts/services, and tests. Do not run it alongside another setpoint publisher. |
| `rzv2h_bringup_drone/` | Launch files compose ActiveTrack, gesture, hand-attitude, and person-centering workflows. Config files provide pipeline parameters; scripts support smoke testing and gesture/service commands. |
| `ai/` | `camera_capture.*` handles V4L2; `ai_thread.*` orchestrates capture/inference; `yolo_detector.*` and `hand_landmark_detector.*` perform AI detection; `gst_h264_streamer.*` sends video; overlay/streaming/obstacle files support annotations and related processing. |
| `systemd/` | Service units and drop-ins define boot ordering, environment, CPU affinity, DDS settings, demo arbitration, and ROS process lifecycle. `start_active_track.sh` starts and supervises ActiveTrack children; `xrce_agent_start.sh` configures and launches the agent. |

For board-side checks, source both ROS environments before using ROS CLI tools:

```bash
source /opt/ros/jazzy/setup.bash
source /home/root/ros2_ws/install/setup.bash

ros2 node list
ros2 topic list -t
ros2 topic info -v /active_track/target
ros2 topic echo --once /fmu/out/vehicle_status
ros2 service list
```

This map summarizes the application source packages and runtime files; it does not enumerate generated `build/` and `install/` outputs or every individual test file.