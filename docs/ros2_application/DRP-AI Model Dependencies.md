## Hand gesture Models?

It depends on what you mean by “hand gesture”:

1. **Body-pose gestures**—for example, raised or extended arms—use the **YOLOv8s-pose model**. It detects a person and estimates 17 body keypoints. The gesture classifier reads those keypoints and emits gesture observations; it does not require the separate 21-point hand model. The board’s default model is configured as `AI_MODEL=/home/root/ai_models/yolov8s_pose_wo_post` in `custom_xrce_agent.env`.

2. **Detailed hand landmarks**—the wrist plus 20 finger/palm points—use a separate **hand-landmark model**. In this application it is loaded only when `HAND_MODEL` is set. Its input is a cropped hand image; the crop can be located using the pose model’s wrist keypoint, or by a hand detector.

3. **Hand-box detection** is an optional additional **YOLOX hand model**, enabled with `HAND_MODEL_YOLOX`. It finds hand boxes directly; the landmark model then estimates points inside those boxes. The application can also use wrist-based cropping instead of YOLOX hand detection.

The relevant implementation is in the platform source: `ai_thread.cpp` loads the configured models and selects the inference path; `yolo_detector.*` handles person detection/pose; `hand_landmark_detector.*` handles the 21-point hand model; and `yolox_hand_detector.*` handles optional hand-box detection.

**Configuration caveat:** the checked-in board environment sets the pose model, but does not set `HAND_MODEL` or `HAND_MODEL_YOLOX`. The agent code treats unset values as disabled. So body-pose gestures have a configured model, but the separate hand-landmark and YOLOX hand models are **not enabled by that environment file as checked in**. The platform model sources include `hand_landmark_256.onnx`, but the product manifest’s current model locks cover the detector and pose models—not a hand-landmark deployment model. Confirm or provide a compatible DRP-AI deployed model directory before enabling `HAND_MODEL`.

## Comparison with `rzv_pose_estimation`

The linked [`rzv_pose_estimation` repository](https://github.com/renesas-rdk/rzv_pose_estimation) is a standalone ROS 2 hand-landmark-estimation package. Its [README](https://github.com/renesas-rdk/rzv_pose_estimation/blob/master/README.md) describes a two-stage pipeline:

- **YOLOX hand detection** locates hands.
- A selectable landmark model estimates hand points: **HRNetV2 hand landmark**, **MediaPipe hand landmark**, or **RTMPose hand**.

Its model assets are under [`config/models/`](https://github.com/renesas-rdk/rzv_pose_estimation/tree/master/config/models), including directories for `yolox_hand`, `hrnetv2_hand_landmark`, `mediapipe_hand_landmark`, and `rtmpose_hand`. Its [`HandLandmarkEstimation` node](https://github.com/renesas-rdk/rzv_pose_estimation/blob/master/src/hand_landmark_estimation_node.cpp) subscribes to `/image_raw` and publishes `bounding_box` and `hand_landmarks` topics. Its camera launch uses a separate `v4l2_camera` node; see [`camera_hand_landmark_estimation.launch.py`](https://github.com/renesas-rdk/rzv_pose_estimation/blob/master/launch/camera_hand_landmark_estimation.launch.py).

| | This drone application | `rzv_pose_estimation` |
|---|---|---|
| Camera ownership | CustomXRCEAgent captures V4L2 frames; it does not normally publish a ROS image topic. | ROS camera node publishes images; estimator subscribes to `/image_raw`. |
| Hand-detection options | Person pose/wrist crop; optional YOLOX hand-box path. | YOLOX hand detection is the documented first stage. |
| Landmark model | DRP-AI hand-landmark model, loaded via `HAND_MODEL`. | HRNetV2, MediaPipe, or RTMPose option. |
| Results | Agent sends pose/hand data through shared memory or UDP bridges; the ROS gesture classifier publishes gesture observations. | Estimator publishes hand bounding boxes and landmarks as ROS topics. |
| Intended integration | Part of the drone’s integrated PX4/ROS control stack. | Reusable standalone hand-landmark ROS package, with camera/static-image launch options and visualization support. |

In short, the linked repository offers a ROS-topic-based hand-landmark pipeline with more selectable landmark models. The drone application integrates inference into the XRCE agent and passes results to its control stack; the separate detailed hand-landmark model is optional and must be configured for that path.