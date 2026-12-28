# Hand Gesture Integration & PX4 Offboard Control Guide

> **Audience:** Developers integrating Hand Gesture AI detection with PX4 Autopilot on the Renesas RZ/V2H SoC.  
> **Key Goal:** Clarify how the on-board AI pipeline directly controls PX4 attitude and throttle, dispel common misconceptions about video streaming vs. flight control, and provide complete, deployable source code.

---

## 1. Addressing Core Questions & Architecture Clarification

### Q1: Is the gesture only streaming video with bounding boxes to QGC, or does it directly control PX4?
**Answer:** The flight control is **100% executed ON-BOARD the RZ/V2H SoC.**  
It is **NOT** processed on the PC. The video stream with bounding boxes sent to QGroundControl (QGC) is strictly an **FPV / monitoring stream**.

```
                   ┌─────────────────────────────────────────────────────────┐
                   │                  Renesas RZ/V2H SoC                     │
                   │                                                         │
[Camera USB/CSI] ─►│ ┌─────────────────────────────────────────────────────┐ │
                   │ │ Cortex-A55 (Linux / ROS 2 Jazzy)                    │ │
                   │ │                                                     │ │
                   │ │  [V4L2 Video Ingestion]                             │ │
                   │ │         │                                           │ │
                   │ │         ▼                                           │ │
                   │ │  [DRP-AI HW Accelerator] (Preprocessing + Inference)│ │
                   │ │         │                                           │ │
                   │ │         ├──────────────────────────────┐            │ │
                   │ │         ▼                              ▼            │ │
                   │ │  [ROS 2 Gesture Node]             [H.264 HW Encoder]│ │
                   │ │   - Calculate Hand Tilt θ          - Render BBox    │ │
                   │ │   - Calculate Throttle T           - RTP / UDP 5600 │ │
                   │ │   - 50 Hz Heartbeat & Setpoint         │            │ │
                   │ │         │                              │            │ │
                   │ │         ▼                              │            │ │
                   │ │  [CustomXRCEAgent]                     │            │ │
                   │ └─────────┼──────────────────────────────┼────────────┘ │
                   │           │ OpenAMP / RPMsg IPC          │              │
                   │           │ (Shared Memory <1ms)         │              │
                   │ ┌─────────▼────────────────────────┐     │              │
                   │ │ Cortex-R8 (FreeRTOS / PX4 v1.16) │     │              │
                   │ │                                  │     │              │
                   │ │  [uxrce_dds_client]              │     │              │
                   │ │         │                        │     │              │
                   │ │         ▼                        │     │              │
                   │ │  [PX4 Attitude/Rate Loop]        │     │              │
                   │ │         │                        │     │              │
                   │ │         ▼                        │     │              │
                   │ │  [PWM Motor Drivers (ESCs)]      │     │              │
                   │ └─────────┬────────────────────────┘     │              │
                   └───────────┼──────────────────────────────┼──────────────┘
                               │                              │
                               ▼                              ▼ UDP Stream
                        [4x Motors / ESCs]              [PC Running QGC]
                         (Roll & Throttle)               (Visual Monitoring)
```

1. **DRP-AI (on CA55):** Processes raw camera frames at 30 fps using dedicated hardware, extracting hand bounding boxes and 21 3D hand keypoints.
2. **ROS 2 Controller (on CA55):** Computes roll angle ($\theta$) from hand tilt and throttle ($T$), publishing `OffboardControlMode` and `VehicleAttitudeSetpoint` at 50 Hz.
3. **Micro-XRCE-DDS Bridge:** Transfers these setpoint messages across the on-chip OpenAMP shared memory link to PX4 running on Cortex-R8.
4. **PX4 (on CR8):** Drives the 4 ESCs / motors via PWM.
5. **QGroundControl (on PC):** Receives an encoded H.264/H.265 video stream over UDP for operator visualization.

---

### Q2: What hand gestures are used to control the drone?

| Gesture | Detection Logic | Drone Action | Control Output |
| :--- | :--- | :--- | :--- |
| **Hand Tilt (Roll)** | Angle between Wrist (Point 0) and Middle MCP (Point 9): $\theta = \arctan2(\Delta x, -\Delta y)$ | **Roll Left / Right** | Roll angle $\phi \in [-25^\circ, +25^\circ]$ mapped into Quaternion `q_d` |
| **Open Palm** | 5 fingers extended | **Ramp thrust to zero** | In `main --live`, ramps down at 0.05 normalized thrust/s; PX4 may independently auto-disarm after landed detection |
| **Thumbs Up** | Thumb extended and pointing up, other fingers curled | **Increase thrust** | +0.01 every 0.25 s after 0.75 s confirmation; capped at 0.30 |
| **Thumbs Down** | Thumb extended and pointing down, other fingers curled | **Decrease thrust** | -0.01 every 0.25 s after 0.75 s confirmation; never raises a value already below 0.05 |
| **Closed Fist** | Hand-only `HAND_FIST` in `hand_v1` | **Optional gesture ARM** | With `main --live --gesture-arm`, a continuous 2 s fist requests Offboard and ARM after fresh-status/preflight checks; body-pose `OBS_FIST` has no motor action |
| **Pinch (Index+Thumb)** | Distance between Index tip (8) and Thumb tip (4) $< 30\text{px}$ | **Target Lock / Engage** | Locks active hand ID |

---

### Q3: Do I need to modify PX4 (`rzv2h_drone_px4`) to send throttle?
**Answer:** **NO source code changes are needed in PX4.**  
PX4 v1.16 on CR8 already has the native `uxrce_dds_client` built-in and configured to receive:
- `/fmu/in/offboard_control_mode`
- `/fmu/in/vehicle_attitude_setpoint`
- `/fmu/in/vehicle_command`

You only need to ensure the runtime parameters on the SD card (`/drone-data/cr8_data/etc/config.txt`) allow bench arming without GPS:
```ini
param set COM_FORCE_OF_ARM 1   # Permit bench arming directly in OFFBOARD
param set COM_OF_NOEST      1   # Allow Offboard without GPS/position estimate
param set COM_OBL_RC_ACT    7   # Action on Offboard loss: Disarm immediately
param set COM_OF_LOSS_T     0.5 # Timeout: 0.5s without heartbeat triggers failsafe
```

---

### Q4: Do I need to modify the Hand Gesture Application?
**Answer:** **YES, you must ensure your ROS 2 node outputs the correct `VehicleAttitudeSetpoint` message.**

#### ⚠️ THE CRITICAL TECHNICAL TRAP: NEGATIVE Z THROTTLE
In PX4, the body coordinate frame is **FRD (Forward - Right - Down)**:
- $+X$: Forward
- $+Y$: Right
- $+Z$: **Downwards towards the ground**

Because $+Z$ points down, **upward thrust against gravity is in the NEGATIVE $Z$ direction.**  
Therefore, in `px4_msgs/msg/VehicleAttitudeSetpoint.msg`:
```python
# thrust_body is a float32[3] array: [X_thrust, Y_thrust, Z_thrust]
# For multicopters: thrust_body[0] = 0.0, thrust_body[1] = 0.0
# thrust_body[2] MUST BE NEGATIVE!
setpoint_msg.thrust_body = [0.0, 0.0, -float(throttle_normalized)]
```
Where `throttle_normalized` is between `0.0` (0%) and `1.0` (100%):
- For bench tests (props-off): use `0.10` to `0.15` (motors spin quietly and differentially audibly).
- **If you pass a positive number (e.g. `+0.15`), PX4 interprets it as pushing down into the floor, and will reject or failsafe disarm!**

---

## 2. Complete Python ROS 2 Node Example

> This embedded example is a legacy reference and does not include the current gesture debounce or hand-label mapping. Use [`script/hand_gesture_px4_1.py`](../script/hand_gesture_px4_1.py) and the [bench run guide](Demo/hand_attitude_script_how_to_run_it_bench_only.md) as the current source. The live thrust mapping is bench-only, requires `main --live`, and must never be tried with propellers installed.

The earlier standalone example below converts hand roll angle and throttle commands into PX4 Offboard setpoints:

```python
#!/usr/bin/env python3
"""
hand_gesture_px4_controller.py
Standalone ROS 2 node bridging Hand Gesture AI output to PX4 Offboard Mode.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import OffboardControlMode, VehicleAttitudeSetpoint, VehicleCommand
import math

class HandGesturePX4Controller(Node):
    def __init__(self):
        super().__init__('hand_gesture_px4_controller')

        # Micro-XRCE-DDS requires BEST_EFFORT reliability and TRANSIENT_LOCAL durability
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Publishers to PX4 uORB topics
        self.offboard_mode_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos_profile)
        self.attitude_setpoint_pub = self.create_publisher(
            VehicleAttitudeSetpoint, '/fmu/in/vehicle_attitude_setpoint', qos_profile)
        self.vehicle_cmd_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos_profile)

        # Control state
        self.target_roll_deg = 0.0      # Commanded roll (-25 to +25 deg)
        self.throttle = 0.10             # 10% throttle for bench test (0.0 to 1.0)
        self.is_armed = False

        # Continuous 50 Hz control loop (mandatory: PX4 failsafes if heartbeat < 2 Hz or gap > 0.5s)
        self.timer = self.create_timer(0.02, self.control_loop_50hz)
        self.get_logger().info("Hand Gesture PX4 Controller initialized at 50 Hz.")

    def update_hand_data(self, wrist_pt, middle_mcp_pt, gesture_name):
        """
        Call this callback whenever a new DRP-AI frame is processed.
        wrist_pt: (x, y) coordinates of keypoint 0
        middle_mcp_pt: (x, y) coordinates of keypoint 9
        """
        # 1. Compute Hand Tilt (Roll Angle)
        dx = middle_mcp_pt[0] - wrist_pt[0]
        dy = middle_mcp_pt[1] - wrist_pt[1]
        raw_angle_rad = math.atan2(dx, -dy)
        raw_angle_deg = math.degrees(raw_angle_rad)

        # Apply deadband (+/- 2 degrees) to eliminate hand tremors
        if abs(raw_angle_deg) < 2.0:
            raw_angle_deg = 0.0

        # Safety clamp to +/- 25 degrees
        self.target_roll_deg = max(min(raw_angle_deg, 25.0), -25.0)

        # 2. Process Discrete Gestures for Throttle & Arming
        if gesture_name == "THUMBS_UP":
            self.throttle = min(self.throttle + 0.01, 0.30)
        elif gesture_name == "THUMBS_DOWN":
            self.throttle = max(self.throttle - 0.01, 0.05)
        elif gesture_name == "FIST":
            self.disarm()

    def control_loop_50hz(self):
        now_us = int(self.get_clock().now().nanoseconds / 1000)

        # A. Publish OffboardControlMode Heartbeat (Must be continuous)
        offboard_msg = OffboardControlMode()
        offboard_msg.timestamp = now_us
        offboard_msg.attitude = True
        offboard_msg.body_rate = False
        offboard_msg.position = False
        offboard_msg.velocity = False
        offboard_msg.acceleration = False
        self.offboard_mode_pub.publish(offboard_msg)

        # B. Convert Roll (deg) to Quaternion [w, x, y, z] (Pitch=0, Yaw=0)
        roll_rad = math.radians(self.target_roll_deg)
        q_w = math.cos(roll_rad / 2.0)
        q_x = math.sin(roll_rad / 2.0)
        q_y = 0.0
        q_z = 0.0

        # C. Publish VehicleAttitudeSetpoint with NEGATIVE Z thrust
        att_msg = VehicleAttitudeSetpoint()
        att_msg.timestamp = now_us
        att_msg.q_d = [q_w, q_x, q_y, q_z]
        att_msg.thrust_body = [0.0, 0.0, -float(self.throttle)]  # Upward thrust is -Z
        self.attitude_setpoint_pub.publish(att_msg)

    def arm(self):
        """Send ARM command to PX4"""
        cmd = VehicleCommand()
        cmd.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        cmd.command = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
        cmd.param1 = 1.0  # 1.0 = Arm
        cmd.target_system = 1
        cmd.target_component = 1
        cmd.source_system = 1
        cmd.source_component = 1
        cmd.from_external = True
        self.vehicle_cmd_pub.publish(cmd)
        self.is_armed = True

    def disarm(self):
        """Send DISARM command to PX4"""
        cmd = VehicleCommand()
        cmd.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        cmd.command = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
        cmd.param1 = 0.0  # 0.0 = Disarm
        cmd.target_system = 1
        cmd.target_component = 1
        cmd.source_system = 1
        cmd.source_component = 1
        cmd.from_external = True
        self.vehicle_cmd_pub.publish(cmd)
        self.is_armed = False

def main(args=None):
    rclpy.init(args=args)
    node = HandGesturePX4Controller()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.disarm()
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
```

---

## 3. Bench Testing Verification Steps (Props-OFF)

1. **Verify Inter-Core Bridge:**
   ```bash
   ls -l /dev/rpmsg*
   source /opt/ros/jazzy/setup.bash
   ros2 topic list | grep /fmu
   ```
   You should see `/fmu/in/offboard_control_mode` and `/fmu/in/vehicle_attitude_setpoint`.

2. **Run Static Test First (No Hand Needed):**
   ```bash
   bash /home/root/test_hand_tilt_static.sh
   ```
   Verifies that DRP-AI loads the test image and computes non-zero raw roll.

3. **Run Live Camera Test:**
   ```bash
   bash /home/root/demo_hand_live.sh 0.10
   ```
   - Hold your hand 1 meter in front of the camera.
   - Tilt hand left/right $\to$ motors adjust RPM to counteract and mirror the roll angle.
   - Press `Ctrl+C` to terminate $\to$ Heartbeat stops $\to$ PX4 auto-disarms within 0.5s.
