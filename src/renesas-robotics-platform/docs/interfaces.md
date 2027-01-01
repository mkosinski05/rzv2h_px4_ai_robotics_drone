# Interface Contracts — rzv2h-platform

> **Rule:** Any change to a topic name, message type, QoS profile, unit, or frame
> convention must update this file BEFORE the code is merged. This is a contract,
> not a description.

---

## 1. Perception Output Contract

### `/active_track/target`

| Field | Value |
|-------|-------|
| Message type | `rzv2h_perception_2d_msgs/msg/Track2D` |
| Publisher | `active_track_selector` node |
| Consumers | `rzv2h_follow_px4`, `rzv2h_follow_twist`, `gesture_classifier` |
| QoS | `BEST_EFFORT`, `KeepLast(1)` |
| Rate | ≤30 Hz (DRP-AI inference bound) |
| Frame ID | `camera` (optical: x-right, y-down, z-forward) |
| Timestamp | Camera frame capture time — NOT node `now()` |

**Semantics:**

```
track_id == 0                        → no target exists; consumer must enter LOST state immediately
track_id != 0 AND is_predicted=false → fresh detection; distance/velocity estimates are reliable
track_id != 0 AND is_predicted=true  → tracker extrapolating (Kalman only); no camera detection
                                       consumer may continue following but with reduced confidence
                                       drone: enters "grace period" before counting as LOST
                                       WL:    treat same as fresh detection (simpler policy)
```

`valid` field meaning: `valid = (track_id != 0 && !is_predicted)`. Redundant with the two
fields above; present for legacy compatibility. Do not use `valid` alone as a LOST signal —
always check `track_id` first.

**Consumer LOST policy summary:**

| Consumer | LOST trigger | Behavior on LOST |
|----------|-------------|-----------------|
| `rzv2h_follow_px4` | `track_id==0` for >500 ms OR `is_predicted=true` for >`target_loss_disengage_s` | FOLLOW→HOLD→DISENGAGE |
| `rzv2h_follow_twist` | `track_id==0` for >500 ms | Publish zero Twist immediately |

**Field conventions:**

| Field | Type | Range | Convention |
|-------|------|-------|-----------|
| `bbox_cx_norm` | float32 | [-1.0, +1.0] | Positive = right of frame |
| `bbox_cy_norm` | float32 | [-1.0, +1.0] | Positive = bottom of frame |
| `bbox_size_ratio` | float32 | [0.0, 1.0] | bbox_area / frame_area |
| `bbox_w`, `bbox_h` | int32 | pixels | Absolute pixel dimensions |
| `vx_px_s`, `vy_px_s` | float32 | px/s | Tracker velocity estimate |
| `age_frames` | int32 | ≥0 | Frames since last detection |

**Lost-target behavior:**
- Publisher continues publishing with `track_id=0` when target is lost (no publish stop)
- Consumers implement their own timeout; recommended threshold = 500 ms
- Drone (`rzv2h_follow_px4`): FOLLOW → HOLD after timeout, DISENGAGE after `target_loss_disengage_s`
- WL (`rzv2h_follow_twist`): publish zero Twist immediately on timeout

---

### `/active_track/tracks`

| Field | Value |
|-------|-------|
| Message type | `rzv2h_perception_2d_msgs/msg/Track2DArray` |
| Publisher | `active_track_tracker` |
| Consumer | `active_track_selector` |
| QoS | `BEST_EFFORT`, `KeepLast(1)` |
| Rate | ≤30 Hz |

---

### `/active_track/detections`

| Field | Value |
|-------|-------|
| Message type | `rzv2h_perception_2d_msgs/msg/Detection2DArray` |
| Publisher | `active_track_detector` (DRP-AI path) or `detection_bridge` (UDP path) |
| Consumer | `active_track_tracker` |
| QoS | `BEST_EFFORT`, `KeepLast(1)` |
| Rate | ≤30 Hz (DRP-AI bound) |

---

### `/active_track/locked_track_id`

| Field | Value |
|-------|-------|
| Message type | `std_msgs/msg/UInt32` |
| Publisher | `active_track_selector` |
| Consumer | `gesture_classifier` |
| QoS | `RELIABLE`, `TRANSIENT_LOCAL`, `KeepLast(1)` |

`data == 0` → no lock.

---

## 2. Gesture Pipeline Contract

### `/perception/poses`

| Field | Value |
|-------|-------|
| Message type | `rzv2h_human_pose_msgs/msg/HumanPose2DArray` |
| Publisher | `pose_bridge` node (from UDP port 50012) |
| Consumer | `gesture_classifier` |
| QoS | `BEST_EFFORT`, `KeepLast(1)` |
| Keypoints | 17 COCO keypoints, normalized [0, 1] within frame |

---

### `/perception/hand_landmarks`

| Field | Value |
|-------|-------|
| Message type | `rzv2h_human_pose_msgs/msg/HandKeypoints2D` |
| Publisher | `hand_bridge` node (from UDP port 50011) |
| Consumer | `gesture_classifier` |
| QoS | `BEST_EFFORT`, `KeepLast(1)` |
| Keypoints | 21 MediaPipe keypoints |

---

### `/perception/gestures`

| Field | Value |
|-------|-------|
| Message type | `rzv2h_hri_msgs/msg/GestureObservation` |
| Publisher | `gesture_classifier` |
| Consumers | `rzv2h_follow_px4` (orbit overlay), `rzv2h_gesture_ctrl_px4` |
| QoS | `RELIABLE`, `KeepLast(10)` |

`gesture` field: enum 0–15. `0` = NONE. `hold_frames` = debounce evidence count.

---

## 3. Motion Command Contract

### `rzv2h_follow_core` — internal struct (not a ROS topic)

```cpp
// Phase 4 struct — NOTE: valid field will be replaced in Phase 4, see below
struct TargetObservation {
    float bearing_norm;      // [-1.0, +1.0], positive = target is RIGHT of frame center
    float distance_error_m;  // positive = target is farther than desired_distance
    bool  has_target;        // false = track_id==0; consumer must enter LOST state
    bool  is_predicted;      // true = Kalman extrapolating; no fresh detection this frame
    float dt_s;              // elapsed time since previous observation
    // NOTE: the old `bool valid` field is removed in Phase 4.
    // Callers must use has_target + is_predicted separately so follow_core
    // can apply the correct policy (grace period vs immediate LOST).
};

struct FollowCommand {
    // Controller convention (NOT REP-103):
    //   yaw_rate > 0 = turn toward positive bearing = turn RIGHT
    //   This matches PX4 NED (clockwise positive) directly.
    //   Twist (REP-103) backend must NEGATE: angular.z = -yaw_rate
    float yaw_rate;     // rad/s, controller convention: positive = turn right
    float forward_vel;  // m/s, positive = forward along body x-axis
    // No lateral or vertical — each backend handles those independently
};
```

**Frame conventions — summary:**

| Field | Convention | PX4 NED mapping | ROS2 Twist mapping |
|-------|-----------|----------------|-------------------|
| `yaw_rate > 0` | Turn RIGHT (controller conv.) | `yawspeed = yaw_rate` (CW positive ✓) | `angular.z = -yaw_rate` (CCW positive in REP-103) |
| `forward_vel > 0` | Forward, body x-axis | NED `vx = forward_vel × cos(yaw)` | `linear.x = forward_vel` |

> **Do not annotate `yaw_rate` with "REP-103"** — it is intentionally opposite.
> The sign flip lives in the Twist adapter, not in `follow_core`.

**Required unit tests for `follow_core` (Phase 4):**

```cpp
// Yaw sign — must be enforced by tests, not just comments
TEST(FollowCore, YawSignPositiveBearing) {
    // Target to the right → yaw_rate must be positive (turn right)
    auto cmd = compute({.bearing_norm=0.5, .has_target=true, ...}, gains);
    EXPECT_GT(cmd.yaw_rate, 0.0f);
}
TEST(TwistAdapter, YawNegated) {
    // follow_core yaw_rate > 0 → Twist angular.z must be negative (REP-103 left=positive)
    auto twist = to_twist({.yaw_rate=1.0f, .forward_vel=0.0f});
    EXPECT_LT(twist.angular_z, 0.0f);
}
TEST(PX4Adapter, YawPassThrough) {
    // follow_core yaw_rate > 0 → PX4 yawspeed must be positive (NED CW=positive)
    auto sp = to_px4_setpoint({.yaw_rate=1.0f, .forward_vel=0.0f}, yaw_ned);
    EXPECT_GT(sp.yawspeed, 0.0f);
}
```

---

### `/fmu/in/trajectory_setpoint` (drone only)

| Field | Value |
|-------|-------|
| Publisher | `rzv2h_follow_px4`, `rzv2h_gesture_ctrl_px4` |
| Rate | 50 Hz (OFFBOARD heartbeat requirement) |
| Frame | NED (North-East-Down), REP-105 |
| Units | velocity: m/s, yaw rate: rad/s |

---

### `/cmd_vel` (ground robot only) — canonical CA55 ecosystem input

| Field | Value |
|-------|-------|
| Message type | `geometry_msgs/msg/Twist` |
| Publishers | Nav2, `teleop_twist_keyboard`, `wl_follower`, `rzv2h_follow_twist`, `rzv2h_gesture_ctrl_twist` |
| Consumer | CA55 `cmd_bridge` (Phase 4 — see [wl_chassis_interfaces.md §Phase 4 CA55 bridge contract](wl_chassis_interfaces.md#phase-4-ca55-bridge-contract)) — converts to `/wl/in/cmd_body` for CR8 |
| QoS | RELIABLE, VOLATILE, KEEP_LAST(10) — matches ROS 2 system defaults |
| Frame | Body (REP-103): `linear.x` = forward, `angular.z` = yaw rate, positive = left |
| Units | `linear.x`: m/s; `angular.z`: rad/s |

`/cmd_vel` is the **only** ROS 2 ecosystem-facing motion-command topic for
ground chassis. Applications never publish directly to `/wl/in/cmd_body`;
the CA55 `cmd_bridge` is the single publisher and CR8 is the single
subscriber. See [wl_chassis_interfaces.md §Architecture summary](wl_chassis_interfaces.md#architecture-summary)
for the full single-subscriber / CA55 fan-in arbitration rule.

---

### `/wl/in/cmd_body` — CA55 bridge → CR8 command (Phase 3.5 contract)

> **Status: contract locked, runtime split across two phases.** Phase 3.5
> ships the message type, QoS, and bridge semantics. The CA55 `cmd_bridge`
> publisher lands in **Phase 4** (`rzv2h_chassis_bridge`); the CR8
> uXRCE-DDS subscriber lands in **Phase 5**. See
> [wl_chassis_interfaces.md](wl_chassis_interfaces.md) for the full contract
> and [wl_transport_decision.md](wl_transport_decision.md) for the underlying
> transport ADR.

**Why not `geometry_msgs/Twist`:** Twist has no field for jump intent or
posture mode. A custom message is required to carry these atomically with
velocity.

**Applications never publish to this topic.** The CA55 `cmd_bridge` is the
single publisher; CR8 is the single subscriber. Velocity intent enters the
bridge via `/cmd_vel`; posture / jump intent input is TBD in Phase 5.

| Field | Value |
|-------|-------|
| Message type | `rzv2h_chassis_msgs/msg/CmdBody` |
| Publisher | CA55 `cmd_bridge` (Phase 4) — single publisher. See [wl_chassis_interfaces.md §Phase 4 CA55 bridge contract](wl_chassis_interfaces.md#phase-4-ca55-bridge-contract) for the implementer-facing spec (stale_timeout_ms=200, NaN immediate safe-stop, uint32 source_stamp_ms, etc.). |
| Subscriber | WL CR8 uXRCE-DDS client → `ControlTask::readAiInput()` FreeRTOS queue (Phase 5) |
| Transport | uXRCE-DDS over OpenAMP/RPMsg ch1 (`rpmsg-service-1`) — **transport only** |
| QoS | `BEST_EFFORT`, `VOLATILE`, `KeepLast(1)` — latest-wins |
| Rate | 50 Hz published; CR8 polls non-blocking at 1 kHz control loop |
| Failsafe | CR8 **local-receive-tick** watchdog (default 100 ms). See [wl_chassis_interfaces.md](wl_chassis_interfaces.md#cr8-stale-command-watchdog-rule). `source_stamp_ms` is NOT the watchdog clock. |

**Message schema `rzv2h_chassis_msgs/msg/CmdBody`:**

See [`app/common/ros/msgs/rzv2h_chassis_msgs/msg/CmdBody.msg`](../app/common/ros/msgs/rzv2h_chassis_msgs/msg/CmdBody.msg)
for the authoritative schema with inline comments. Fields:

| Field | Type | Semantics |
|---|---|---|
| `source_stamp_ms` | `uint32` | CA55 monotonic ms at publish. For **latency telemetry / rosbag correlation only** — NOT for CR8 watchdog. CR8 uses a local receive tick. Rollover-safe unsigned subtraction. |
| `linear_x_mps` | `float32` | Forward velocity, m/s. |
| `angular_z_radps` | `float32` | Yaw rate, rad/s, positive = turn left (REP-103). |
| `posture_mode` | `uint8` enum | `POSTURE_UNCHANGED=0` (default), `POSTURE_STAND=1`, `POSTURE_CROUCH=2`, `POSTURE_PRONE=3`. Optional chassis extension; non-legged chassis ignore unsupported values deterministically (treat as UNCHANGED). |
| `jump_sequence` | `uint32` | Counter that increments **per new jump event, NOT per publish**. `0` = no event / initial. CR8 fires once when `msg.jump_sequence != 0 && msg.jump_sequence != last_jump_sequence`. **Suppress-first-sample** required on CR8 boot / subscriber reconnect (initialise `last_jump_sequence = msg.jump_sequence` without firing). |

**ABI rules.** The message follows
[ADR-003 `CmdBody` ABI evolution](adr/003-cmdbody-abi-evolution.md):
no reorder, no rename, no removal, no silent appends. Breaking changes
ship as `CmdBodyV2.msg`.

**Frame convention:**

| Field | Convention |
|-------|-----------|
| `linear_x_mps > 0` | Forward (body +x axis) |
| `angular_z_radps > 0` | Turn left (REP-103) |
| CR8 yaw mapping | CR8 `_targetYawRate` = `-angular_z_radps` (negate for NED motor convention; see [wl_chassis_interfaces.md](wl_chassis_interfaces.md)) |

**Command limits (enforced on CR8 before `computeControl()`):**

| Field | Limit |
|-------|-------|
| `linear_x_mps` | ±0.5 m/s (clamped in `readAiInput`) |
| `angular_z_radps` | ±1.2 rad/s (clamped in `readAiInput`) |

These limits mirror `wl_follower.yaml: v_max` and `yaw_rate_max` in
[safety.md §5](safety.md).

**`jump_trigger` → `jump_sequence` migration** — see the per-field table in
[wl_chassis_interfaces.md](wl_chassis_interfaces.md#cmdbody--aicommandpacket-migration-table).
This is an **intentional semantic upgrade** requiring a CR8 code change at
Phase 5: replace the rising-edge detector with counter-diff dedup.

**Transition from `AiCommandPacket`:**

| Phase | Transport | Message format |
|-------|-----------|---------------|
| Current (HilBridge) | RPMsg `"rpmsg-hil"`, custom binary | `AiCommandPacket` 18-byte packed |
| Phase 5 production | OpenAMP/RPMsg ch1 (`rpmsg-service-1`), uXRCE-DDS | `rzv2h_chassis_msgs/msg/CmdBody` |
| HIL build (coexistence) | Both endpoints active via `#ifdef WL_HIL_BUILD` | Both formats active |

---

### `/odom`, `/joint_states`, `/diagnostics`, `/tf`, `/tf_static` (ground robot)

These are the standard ROS 2 ecosystem topics CR8 must source (directly or
via CA55 bridges) so Nav2, RViz2, and rosbag2 work out of the box. The
full per-topic spec lives in
[wl_chassis_interfaces.md](wl_chassis_interfaces.md#topic-table).
Summary:

| Topic | Type | Source | Rate | QoS |
|---|---|---|---|---|
| `/odom` | `nav_msgs/Odometry` | CR8 (Phase 5) | 50 Hz | RELIABLE KEEP_LAST(10) |
| `/joint_states` | `sensor_msgs/JointState` | CR8 (Phase 5) | 50 Hz | RELIABLE KEEP_LAST(10) |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | CR8 + CA55 nodes | 1 Hz | RELIABLE KEEP_LAST(10) |
| `/tf` | `tf2_msgs/TFMessage` | **CA55 only** (`odom_to_tf` bridge + `robot_state_publisher`) | ≤50 Hz | RELIABLE KEEP_LAST(100) |
| `/tf_static` | `tf2_msgs/TFMessage` | **CA55 only** (`robot_state_publisher`) | 1× | RELIABLE **TRANSIENT_LOCAL** KEEP_LAST(1) |

**CR8 does NOT publish `/tf` or `/tf_static` directly.** See
[coordinate_frames.md](coordinate_frames.md) for the full REP-105 frame
tree and broadcaster ownership.

Chassis heartbeat / watchdog state is reported through `/diagnostics` as a
`DiagnosticStatus` entry with `name="chassis_heartbeat"`. See
[wl_chassis_interfaces.md](wl_chassis_interfaces.md#chassis-heartbeat--watchdog-state).

---

## 4. UDP Internal Ports (CustomXRCEAgent → ROS2 bridge)

| Port | Content | Consumer node |
|------|---------|--------------|
| 50010 | DetectionArray (binary) | `detection_bridge` or `rzv2h_detect` |
| 50011 | HandKeypoints (binary) | `hand_bridge` (`rzv2h_pose_sense`) |
| 50012 | HumanPose2DArray (binary) | `pose_bridge` (`rzv2h_pose_sense`) |

Port changes must be updated in both the agent source and the bridge node config.

---

## 5. POSIX SHM Fast Path (optional, drone only)

| Path | Content | Writer | Reader |
|------|---------|--------|--------|
| `/dev/shm/rzv2h_pose_q` | Ring buffer — HumanPose2DArray | Agent AI thread | `gesture_classifier` |
| `/dev/shm/rzv2h_hand_q` | Ring buffer — HandKeypoints | Agent AI thread | `gesture_classifier` |

**ABI:** version byte at offset 0. Mismatch → classifier falls back to UDP path.

---

## 6. Backward Compatibility Rules

1. **Message schema evolution:** follows the owning package's ABI policy.
   - For `rzv2h_chassis_msgs`, see
     [`adr/003-cmdbody-abi-evolution.md`](adr/003-cmdbody-abi-evolution.md) —
     in particular **no silent appends**; breaking changes ship as a new
     message (e.g. `CmdBodyV2.msg`), and every schema change requires a
     coordinated CR8-firmware + CA55-install rebuild plus a new
     `rzv2h-platform` release tag. rosbag2 cross-version replay is
     unsupported.
   - For the capability msg packages (`rzv2h_perception_2d_msgs`, `rzv2h_human_pose_msgs`,
     `rzv2h_hri_msgs`, `drone_gesture_msgs`) and `px4_msgs`, the prior add-only rule applies pending
     their own ABI ADRs: **only ADD new fields** (no removal, rename, or type change).
2. **Topic names:** frozen after Phase 3; rename requires a deprecation period of ≥1 sprint
3. **QoS:** immutable after robot deployment; silent QoS mismatch is a real bug
4. **UDP ports:** frozen after Phase 2
5. **SHM ABI version:** increment on any layout change; reader must check before mmap

---

## 7. Message Package Naming — capability ABI (DONE, codex scaling review #1)

The msg ABI was reshaped from product-named packages into **capability-named** packages (board-gated on
.141 + .140). Done — the old `active_track_msgs`/`gesture_msgs` are removed. The split also separates
gesture **observation** (neutral, common) from robot **action intent** (product-side controller).

| Retired package · type | Capability package · type | Capability / owner |
|---|---|---|
| `active_track_msgs/{Detection,DetectionArray}` | `rzv2h_perception_2d_msgs/{Detection2D,Detection2DArray}` | perception_2d (common) |
| `active_track_msgs/{TrackedObject,TrackedObjectArray}` | `rzv2h_perception_2d_msgs/{Track2D,Track2DArray}` | perception_2d (common) |
| `active_track_msgs/srv/SetTargetSelection` | `rzv2h_perception_2d_msgs/srv/SetTrack2DSelection` | perception_2d (common) |
| `gesture_msgs/{PoseKeypoint(s),PoseKeypointsArray,HandKeypoints}` | `rzv2h_human_pose_msgs/{Keypoint2D,HumanPose2D,HumanPose2DArray,HandKeypoints2D}` (+ `keypoint_format`) | human_pose (common) |
| `gesture_msgs/GestureCommand` (action-flavored) | `rzv2h_hri_msgs/GestureObservation` (neutral body-pose + `OBS_CUSTOM`/`label`/`vocabulary`/`body_part`) | human_gesture (common) |
| `gesture_msgs/{GestureControllerState,SetGestureMode}` | `drone_gesture_msgs/{GestureControllerState,SetGestureMode}` | **drone product** (PX4 follow controller) |
| `rzv2h_chassis_msgs/CmdBody` | (kept — CR8 OpenAMP ABI, not renamed) | mobile_base |

The observation→action mapping (`ARMS_CROSSED_CHEST`→LAND, `HANDS_ON_HEAD`→RTL, `RIGHT_FOREARM_*`→ORBIT)
lives in the drone `gesture_controller` (product), not in common. `rzv2h_manipulation_msgs` is intentionally
NOT scaffolded (no manipulator spec yet; use `geometry_msgs/WrenchStamped` when needed).

**Rules:**
- No code in Phase 0–5 may `#include` or `import` the Phase 6 package names.
- Phase 6 rename requires compatibility shims (type aliases / re-export packages) so
  existing rosbags and downstream consumers keep working.
- The rename only happens when Phase 1–5 CI is green and both robot repos build cleanly.

---

## 8. ROS / Middleware Versions (pinned)

| Component | Version | Notes |
|-----------|---------|-------|
| ROS 2 distro | **Jazzy** | Ignore any "Humble" references in older READMEs |
| FastDDS (agent) | **3.6.1** | Renesas-built, ships with CustomXRCEAgent |
| FastDDS (ROS2 rmw) | **3.5.x** | System install at `/opt/ros/jazzy/` |
| PX4 | **release/1.16** | As static library on CR8 |
| px4_msgs | **release/1.16** branch | `github.com/PX4/px4_msgs` |
| Micro-XRCE-DDS-Agent base | eProsima fork, Renesas patches applied | See `ca55/agent/` fork notes |
| DRP-AI Translator | 3.x (current Renesas release) | Match version to installed toolchain |

FastDDS 3.6.1 (agent) ↔ 3.5.x (ROS2 rmw) coexistence is validated (2026-04).
Upgrading either version requires end-to-end validation with `ros2 topic echo /fmu/out/vehicle_status`.
