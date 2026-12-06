# Quickstart Guide — Hand Gesture Offboard Demo on Renesas RZ/V2H

Welcome! This package contains the **RZ/V2H Autonomous Drone** codebase integrating **PX4 Autopilot v1.16** (running on Cortex-R8 FreeRTOS) and **ROS 2 Jazzy with DRP-AI Vision** (running on Cortex-A55 Linux).

It is pre-configured to run and iterate upon the **Hand Gesture Demo** (hand tilt controlling drone roll and gestures commanding throttle/flight states).

---

## 1. Documentation Index

Before modifying or flashing code, please review these key references:

| Document | Content |
| :--- | :--- |
| **[docs/HAND_GESTURE_PX4_INTEGRATION_GUIDE.md](docs/HAND_GESTURE_PX4_INTEGRATION_GUIDE.md)** | **Essential Reading:** Complete explanation of on-board AI vs. QGC streaming, hand gestures to attitude/throttle mapping, negative Z thrust convention, and Python code walkthrough. |
| **[docs/QGC_VIDEO_STREAMING_SETUP.md](docs/QGC_VIDEO_STREAMING_SETUP.md)** | How to configure live H.264 video streaming with AI overlays from RDK to QGroundControl on your PC. |
| **[docs/SD_CARD_SERVICES_SETUP.md](docs/SD_CARD_SERVICES_SETUP.md)** | How to set up SD card partitions (`p2` rootfs, `p3` persistent `/drone-data`) and systemd autonomy services. |
| **[examples/hand_gesture_offboard_controller.py](examples/hand_gesture_offboard_controller.py)** | Clean reference ROS 2 Python node publishing setpoints to PX4. |
| **[docs/HARDWARE.md](docs/HARDWARE.md)** | 40-pin GPIO pinout, ESC wiring, PM03D power distribution, and sensor connections. |
| **[docs/SETUP.md](docs/SETUP.md)** | Toolchain installation, U-Boot environment commands, and build instructions. |

---

## 2. Absolute Safety Requirement

> [!CAUTION]
> **PROPS OFF AT ALL TIMES DURING BENCH TESTING.**  
> Never attach propellers while developing, debugging, or bench-testing vision and flight control algorithms in the lab. Keep your RC transmitter in hand with the designated Kill Switch configured.

---

## 3. Fast Verification on the Running Board

### Step 1: Verify Hardware & Inter-Core Connections
Power on the RZ/V2H RDK board and log in via SSH:
```bash
# Check USB camera
ls -l /dev/video*

# Check OpenAMP inter-core RPMsg channels (CR8 <-> CA55)
ls -l /dev/rpmsg*

# Verify ROS 2 to PX4 topics are bridged
source /opt/ros/jazzy/setup.bash
ros2 topic list | grep /fmu
```
*(If `/fmu/in/...` and `/fmu/out/...` appear, the high-speed bridge between ROS 2 and PX4 is active).*

---

### Step 2: Test AI Detection with a Static Image
To verify that the DRP-AI hardware accelerator and angle calculation are working without waving a hand:
```bash
bash /home/root/test_hand_tilt_static.sh
```
Expected output in terminal:
`raw_roll=<ANGLE>° valid-hand: 51/51 (100%)`.

---

### Step 3: Test with Live Camera & Hand Gestures
Run the live bench demo script:
```bash
bash /home/root/demo_hand_live.sh 0.10
```
- Place your hand 0.5m – 1.5m in front of the camera.
- Tilt your hand left or right $\to$ The 4 motors will differentially adjust RPM to mirror the commanded bank angle.
- Press `Ctrl + C` $\to$ Heartbeat ceases $\to$ PX4 instantly and safely disarms within 0.5s.

---

## 4. Video Streaming to QGroundControl (PC)

1. On the RDK board, set your PC's IP address in `/etc/default/custom_xrce_agent`:
   ```bash
   QGC_IP_CANDIDATES=192.168.1.101   # Replace with your PC IP
   ```
2. Restart the service:
   ```bash
   systemctl restart custom_xrce_agent.service
   ```
3. Open **QGroundControl** on your PC:
   - Navigate to **Application Settings** $\to$ **Video**.
   - Set **Video Source:** `UDP h.264 Video Stream`, **UDP Port:** `5600`.
   - The live camera feed with AI bounding boxes will appear on your screen!

For complete network and firewall details, see [docs/QGC_VIDEO_STREAMING_SETUP.md](docs/QGC_VIDEO_STREAMING_SETUP.md).
