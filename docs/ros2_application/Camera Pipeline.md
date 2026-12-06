

The application that starts camera capture is the **CustomXRCEAgent’s drone AI camera thread**—not a ROS 2 node. The call chain is:

```text
custom_xrce_agent.service
  → xrce-agent-start
    → /usr/bin/CustomXRCEAgent --qgc-ip ... --ai-camera /dev/video0 ...
      → agent_plugin_pre_platform_init()
        → pthread_create(ai_camera_thread_func)
          → camera.Init(...)
            → V4L2 opens and starts /dev/video0
```

### 1. Linux starts the XRCE agent

`custom_xrce_agent.service` runs `xrce_agent_start.sh`. The script builds the agent’s command-line arguments from its environment, including the camera and QGC destination:

```bash
args=(-c "$COMM_CORE" -v "$VERBOSITY")
[[ -n "$live_csv" ]]      && args+=(--qgc-ip "$live_csv")
[[ -n "${AI_CAMERA:-}" ]] && args+=(--ai-camera "$AI_CAMERA")
[[ -n "$selected_model" ]] && args+=(--ai-model "$selected_model")

exec /usr/bin/CustomXRCEAgent "${args[@]}"
```

The board defaults for those values are in `custom_xrce_agent.env`, including `AI_CAMERA=/dev/video0`, `CAM_WIDTH=640`, `CAM_HEIGHT=480`, and `CAM_FPS=30`.

### 2. The agent starts the drone plugin’s camera thread

During agent initialization, `custom_agent.cpp` calls `agent_plugin_pre_platform_init()`.

The drone implementation is in `agent_plugin_drone.cpp`. It starts the camera thread only when a QGC destination IP is configured:

```cpp
extern "C" void agent_plugin_pre_platform_init(void)
{
    if (!s_ai_cfg.qgc_dest_ip || s_ai_cfg.qgc_dest_ip[0] == '\0') return;

    ai_thread_running = true;
    pthread_create(&s_ai_thread, nullptr, AI::ai_camera_thread_func, &s_ai_cfg);
}
```

The command-line `--qgc-ip` argument sets that destination. **So if there is no QGC IP, this plugin returns without starting the AI camera thread**, even if `AI_CAMERA` is set.

### 3. The camera thread opens the device

The thread entry point is `ai_camera_thread_func() in ai_thread.cpp`. It creates `CameraCapture` and initializes it using the configured device, dimensions, and frame rate:

```cpp
CameraCapture camera;
if (!camera.Init(cfg->camera_device, cfg->camera_width, cfg->camera_height,
                 cfg->camera_fps)) {
    AI_ERR("Failed to open camera %s", cfg->camera_device);
    return nullptr;
}
```

`CameraCapture::Init()` opens the V4L2 device, negotiates MJPEG or YUYV, sets up memory-mapped buffers, and starts video streaming. The thread then repeatedly grabs frames, converts them to BGR, and passes them to the AI inference pipeline.

When a QGC destination is configured, the same thread also initializes the GStreamer video streamer. **That video stream goes to QGC; it is not a ROS image topic.** The thread separately sends detection/pose results to the ROS application through its configured UDP and shared-memory paths.

There are a few likely causes here, and the repository configuration points to two important ones: **inference is disabled in `normal` mode**, and the checked-in agent environment does **not** configure either hand model.

### Check the camera format and startup logs

The agent logs the V4L2 format it negotiated at startup. On the board, run:

```bash
journalctl -b -u custom_xrce_agent.service -o cat \
  | grep -E 'Negotiated format|MJPEG decode fatal|DRP-AI model|Hand landmark|yolox_hand|GST-H264'
```

Look for a line like `[Camera] Negotiated format: 640x480 MJPEG` or `YUYV`. MJPEG decode failures are logged separately; successful decoding is not logged per frame.

### Does the camera pipeline decode MJPEG?

Yes. `CameraCapture::GrabFrame()` decodes MJPEG with libjpeg, swaps RGB to BGR, and returns BGR frames. If the camera negotiates YUYV instead, the code converts YUYV to BGR.

The QGC video path then declares its input as BGR and converts it to I420 before hardware encoding in `gst_h264_streamer.cpp`. That means a green/purple image could come from a color-order or conversion problem somewhere in capture, BGR handling, GStreamer, or the hardware encoder. The source shows the intended conversions, but I can’t determine the specific fault without observing the board’s stream.

### Why AI may not detect anything

- **`normal` mode skips all inference.** `runtime_config.h` initializes the demo mode to `DEMO_NORMAL`; `ai_thread.cpp` explicitly skips inference in that mode. Selecting `VIEW_MODE=person` alone does not enable inference. The selected demo mode must be an inference mode, such as `active_track` or `hand_tilt`.
- **Person model:** the configured `AI_MODEL` is YOLOv8s-pose; if that model is missing or unusable, the launcher can fall back to detection-only YOLOv8n. The fallback can detect objects but has no pose keypoints. Check startup logs for model selection and for `DRP-AI model ready — inference active` versus `DRP-AI model failed to load`.
- **Hand model:** `HAND_MODEL_YOLOX` enables YOLOX hand-box detection and `HAND_MODEL` enables 21-point hand landmarks. The checked-in `custom_xrce_agent.env` sets both paths to their deployed model directories. Confirm the files exist on the board and inspect startup logs for successful initialization. The hand-landmark decoder accepts the deployed model's `[1,21,64,64]` heatmap output.

To check whether detections are reaching ROS, source the board ROS setup and inspect the topic:

```bash
source /opt/ros/jazzy/setup.bash
source /home/root/ros2_ws/install/setup.bash
ros2 topic hz /active_track/detections
ros2 topic echo --once /active_track/detections
```

An array can be published even when it contains zero detections, so inspect its `detections` field as well as whether messages arrive.

### Can you force YUYV?

Yes, but **there is no format environment variable in the current code**. `CameraCapture::Init()` always requests MJPEG first and only tries YUYV if the camera/driver rejects MJPEG. To test YUYV reliably, the capture code would need a format option or a change to try YUYV first. Setting the format with `v4l2-ctl` before starting the agent is not reliable because the agent requests its preferred format again when it opens the camera.

### What is the stream component?

The QGC stream is **not a ROS node**. It is the agent’s `GstH264Streamer`: it takes captured BGR frames, draws overlays, converts and hardware-encodes them, then sends RTP video to QGC over UDP port `5600`. The separate `UdpImageStreamer` is a JPEG-over-UDP debug streamer; it is not the normal QGC video path.

For the hue issue, compare the live negotiated-format log with a YUYV-first build/test. If YUYV looks correct but MJPEG does not, that narrows the issue to the MJPEG decode path; if both look wrong, investigate the BGR-to-GStreamer/encoder conversion or the receiver’s codec settings.