# Video Streaming Setup Guide: RZ/V2H RDK to QGroundControl

This document provides a step-by-step procedure to stream live video (with AI bounding box and skeleton overlays) from the **Renesas RZ/V2H RDK** board to **QGroundControl (QGC)** running on a host PC.

---

## 1. Streaming Architecture Overview

```
[ Camera /dev/video0 ] 
       │
       ▼
[ DRP-AI Preprocessing & Inference ] (Hardware accelerated)
       │
       ▼
[ AI Overlay Renderer ] (Draws Bounding Box / Hand 21 Keypoints onto frames)
       │
       ▼
[ Renesas OMX Hardware H.264 Encoder ] (omxh264enc: ~5-8% CA55 CPU load)
       │
       ▼
[ RTP H.264 Payloader (Payload Type: 96) ]
       │
       ▼
[ UDP Network Socket ] ──(Wi-Fi / Ethernet Network)──► [ Host PC (Port 5600) ]
                                                              │
                                                              ▼
                                                     [ QGroundControl FPV ]
```

---

## 2. Network Prerequisites

Both the RZ/V2H RDK board and the host PC must be on the same local network subnet:

1. **Option A: Router / Wi-Fi Access Point (Recommended)**
   - Connect both RDK and PC to the same Wi-Fi router.
   - Example:
     - Board IP: `192.168.1.100`
     - PC IP: `192.168.1.101`

2. **Option B: PC Mobile Hotspot**
   - Enable Wi-Fi Hotspot on Windows or Linux PC.
   - PC Hotspot Gateway IP is usually `192.168.137.1` (Windows) or `10.42.0.1` (Linux `nmcli`).
   - Connect RDK to the hotspot SSID.

3. **Option C: Direct Ethernet Cable**
   - Connect an RJ45 Ethernet cable between PC and RDK.
   - Set static IPs on both machines (e.g. PC: `192.168.0.100/24`, RDK: `192.168.0.141/24`).

*Verify connectivity by pinging between the PC and the RDK board.*

---

## 3. RDK Board Configuration

Video streaming parameters are defined in `/etc/default/custom_xrce_agent` on the RDK root filesystem.

Edit this file on the board:
```bash
nano /etc/default/custom_xrce_agent
```

Ensure the following variables are configured:

```ini
# ── Target PC IP Address ────────────────────────────────────────────────────
# Set this to your PC's IP running QGroundControl:
QGC_IP_CANDIDATES=192.168.1.101

# Disable ping probe for instant streaming at cold-boot:
QGC_PROBE_ENABLED=0

# ── Video Encoder Settings ──────────────────────────────────────────────────
# Renesas Hardware Encoder target bitrate (2 Mbps is optimal for 640x480 @ 30fps):
QGC_BITRATE=2000000

# Video Codec: h264 (Standard for QGC) or h265
QGC_CODEC=h264

# IDR Keyframe interval (every 3-5 frames ensures fast recovery from packet drops):
QGC_IDR_INTERVAL=3

# ── Camera Device ───────────────────────────────────────────────────────────
AI_CAMERA=/dev/video0
CAM_WIDTH=640
CAM_HEIGHT=480
CAM_FPS=30

# Mandatory: Limit TVM thread pool to 1 to preserve CPU for video encoding:
TVM_NUM_THREADS=1
```

Restart the agent service to apply changes:
```bash
systemctl restart custom_xrce_agent.service
```

---

## 4. QGroundControl (PC) Configuration

1. Launch **QGroundControl** on your PC.
2. Click the **Q** icon in the top-left corner to open **Application Settings**.
3. Select the **Video** tab on the left.
4. Set the following options:
   - **Video Source:** `UDP h.264 Video Stream` (or `UDP h.265 Video Stream` if `QGC_CODEC=h265`)
   - **UDP Port:** `5600` (Default standard port)
   - **Aspect Ratio:** `4:3` (or `16:9` depending on camera)
5. Return to the main Fly screen.  
   The live camera feed with AI bounding boxes will appear in the bottom-left thumbnail or full-screen when toggled!

```
┌─────────────────────────────────────────────────────────────┐
│ QGroundControl - Application Settings                       │
│                                                             │
│   General        Video Settings                             │
│   Comm Links     ──────────────                             │
│   Offline Maps   Video Source: [ UDP h.264 Video Stream ▼ ] │
│ ► Video          UDP Port:     [ 5600                     ] │
│                  Aspect Ratio: [ 4:3                      ] │
└─────────────────────────────────────────────────────────────┘
```

---

## 5. Alternative Verification Without QGC

If you want to test video reception before opening QGroundControl:

### Method A: Using `ffplay` (Linux / macOS / Windows with FFmpeg)
Copy [`board/ca55/tools/qgc_stream_receiver.sdp`](../board/ca55/tools/qgc_stream_receiver.sdp) to your PC and run:
```bash
ffplay -fflags nobuffer -flags low_delay -i qgc_stream_receiver.sdp
```

### Method B: Using Standalone GStreamer on Board
You can manually test the hardware H.264 pipeline on the board using [`board/ca55/tools/qgc_stream.sh`](../board/ca55/tools/qgc_stream.sh):
```bash
# On RDK board (replace with your PC IP):
bash /home/root/qgc_stream.sh 192.168.1.101 --bitrate 2000000 --fps 30 --port 5600
```
This script executes the native hardware GStreamer pipeline:
```bash
gst-launch-1.0 -e \
    v4l2src device=/dev/video0 ! \
    "video/x-raw,width=640,height=480,framerate=30/1" ! \
    videoconvert ! \
    "video/x-raw,format=I420" ! \
    omxh264enc target-bitrate=2000000 control-rate=variable ! \
    "video/x-h264,stream-format=byte-stream,profile=main" ! \
    h264parse ! \
    rtph264pay config-interval=1 pt=96 ! \
    "application/x-rtp,media=video,encoding-name=H264,payload=96" ! \
    udpsink host=192.168.1.101 port=5600 sync=false
```

---

## 6. Troubleshooting

| Issue | Cause | Solution |
| :--- | :--- | :--- |
| **QGC shows black screen / "Waiting for Video"** | Host firewall blocking UDP port 5600 | Allow inbound UDP traffic on port `5600` in Windows Defender Firewall or Linux `ufw allow 5600/udp`. |
| **Stream arrives with heavy lag (>1 second)** | TVM thread pool oversubscribing CPU | Ensure `TVM_NUM_THREADS=1` is set in `/etc/default/custom_xrce_agent`. |
| **Video freezing periodically** | Wi-Fi packet drops & infrequent keyframes | Set `QGC_IDR_INTERVAL=3` in `/etc/default/custom_xrce_agent` to send keyframes every 100ms. |
| **Camera device missing** | USB connection loose or autosuspend active | Verify `/dev/video0` exists with `ls /dev/video*`. Ensure `usbcore.autosuspend=-1` is present in U-Boot `bootargs`. |
