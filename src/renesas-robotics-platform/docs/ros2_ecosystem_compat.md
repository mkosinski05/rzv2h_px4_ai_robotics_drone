# ROS 2 ecosystem compatibility matrix — rzv2h-platform

This document tracks how close the platform is to drop-in compatibility with
the standard ROS 2 ecosystem tools (Nav2, MoveIt 2, RViz2, rosbag2,
diagnostic_aggregator, tf2). The matrix is split into **5 distinct readiness
levels** because conflating "visualization works" with "planning works" hides
real gaps.

> **Status convention.** "Implemented" means a real-robot publisher/subscriber
> exists in the platform today and produces standard-typed data at the spec'd
> rate and QoS. "Contract" means the topic/type/QoS is locked in Phase 3.5
> but no runtime node ships it yet.

## Blocker IDs (referenced in the matrix)

Defined in [wl_chassis_interfaces.md](wl_chassis_interfaces.md) and
tracked across phases:

- **B1** — `rzv2h_chassis_msgs` package missing. *(Resolved by Phase 3.5.)*
- **B2** — No real-robot `/odom` publisher on CA55.
- **B3** — No real-robot `/joint_states` publisher on CA55.
- **B4** — No real-robot `/tf` / `/tf_static` broadcast on CA55.
- **B5** — CR8 has no uXRCE-DDS client.

## Readiness matrix

| Level | Definition | Required topics + frames + QoS | Status today | Outstanding blockers | Target phase |
|---|---|---|---|---|---|
| **RViz2 visualization** | A user can launch RViz2, fix-frame to `odom`, and see the robot model move correctly with sensor data overlays. | URDF loaded via `robot_state_publisher`; `/joint_states` (sensor_msgs/JointState, RELIABLE); `/tf` (RELIABLE) + `/tf_static` (RELIABLE TRANSIENT_LOCAL) populated from URDF + odom. | **Phase 5A**: CA55 TF chain `odom → base_footprint → base_link` complete for standing-posture bring-up (static TF opt-in via `enable_base_footprint_tf=true`). `robot_state_publisher` + URDF fix pending (Phase 5B). Joint transforms pending real CR8 `/joint_states` (Phase 5B+). | B3, B5 (B4 capability shipped — opt-in) | Phase 5B (URDF + CR8 sources) |
| **MoveIt 2 visualization** | A user can launch the MoveIt 2 MotionPlanning RViz panel and see joint groups, but NOT plan or execute. | RViz2 reqs + an SRDF describing planning groups; `joint_state_publisher` or live `/joint_states` source. | Not started. SRDF absent; no MoveIt 2 launch wired. | B3, B4, B5, + SRDF authoring | post-Phase 5 |
| **MoveIt 2 planning / control** | OMPL or another planner produces a trajectory; ros2_control actuates joints via `FollowJointTrajectory`. | All MoveIt 2 visualization reqs + `controller_manager` + a `JointTrajectoryController` (or compatible) advertising `FollowJointTrajectory`. | Not started. No `controller_manager` on either CA55 or CR8; ros2_control absent. | controllers absent; planning groups undefined | not scheduled |
| **Nav2 runtime** | Map → localize → plan → control → recover loop drives the robot autonomously. | `/odom` (nav_msgs/Odometry, RELIABLE, `child_frame_id="base_footprint"`); `/tf` (`odom → base_footprint` + URDF chain below `base_link`); `/cmd_vel` consumer; one costmap sensor (LiDAR/depth). Nav2 `robot_base_frame=base_footprint` (NOT `base_link`). Nav2 stack itself launched. | **Phase 5A**: Frame tree `odom → base_footprint → base_link` complete for bring-up tests (static `base_footprint → base_link`, opt-in). Real `/odom` from CR8 still pending Phase 5B. Nav2 EKF and costmap unsupported until Phase 5B (requires valid `/odom.header.stamp` from CR8 clock sync). | B2, B5; sensor integration | Phase 5B + Phase 6 |
| **rosbag2 record / replay** | A bag recorded on the robot can be replayed on a developer box and produce deterministic, type-resolvable messages. | All published topics use either upstream standard message packages (`geometry_msgs`, `nav_msgs`, `sensor_msgs`, `diagnostic_msgs`, `tf2_msgs`) or a platform-owned package installable from the same release (`rzv2h_chassis_msgs`). Static TF emitted before bag start. | Partially blocked. Custom types must build on every bag consumer. | B1 (this phase removes it) | unblocked after Phase 3.5 ships `rzv2h_chassis_msgs` |

## Per-ecosystem notes

### RViz2

- **Phase 5A status**: `chassis_bridge.launch.py` ships an opt-in static TF
  for `base_footprint → base_link` (`enable_base_footprint_tf=true`,
  `base_link_z_offset=0.3 m`). This completes the CA55-side TF chain
  `odom → base_footprint → base_link` for standing-posture RViz2 bring-up
  without waiting for Phase 5B URDF changes. It is off by default — enable
  only for bring-up before Phase 5B lands. Disable when `robot_state_publisher`
  + URDF is active to prevent duplicate TF.
- **`use_ros_now_stamp` limitation**: the `odom_to_tf_node` param
  `use_ros_now_stamp=true` overrides **only the TF broadcast timestamp** with
  the CA55 system clock. It does NOT fix `/odom.header.stamp` or
  `/joint_states.header.stamp`. Consequently:
  - ✅ RViz2 TF visualization: works (TF has valid CA55 stamp).
  - ❌ Nav2 EKF: unsupported — `/odom` still has the original CR8 stamp.
  - ❌ rosbag2 replay: unsupported — TF and `/odom` timestamps are mismatched.
  - ❌ `robot_state_publisher` / `joint_states` consumers: unsupported.
  Set `use_ros_now_stamp=false` in production once CR8 clock sync
  (`clock_settime` RPC, Phase 5B) is working.
- **What was missing before Phase 5A**: no node producing `odom → base_footprint`
  on `/tf` for the real robot; `base_footprint → base_link` unpopulated.
- **What's still missing**: no node feeding `/joint_states` with live CR8 motor
  positions (`hil_joint_state_bridge.py` is the HIL SIL path only). No real
  `/odom` from CR8 (requires Phase 5B uXRCE-DDS firmware).
- **Phase 5B unblock path**: CR8 uXRCE-DDS client publishes `/joint_states` +
  `/odom` (with `child_frame_id="base_footprint"`) with CA55-synced
  `header.stamp`. URDF updated to root at `base_footprint`; `robot_state_publisher`
  replaces the Phase 5A static TF.

### MoveIt 2 visualization vs planning/control

We deliberately split these because users often request "MoveIt support" when
they mean visualization only, which is much cheaper to enable.

- **Visualization-only** needs an SRDF and the existing `/joint_states` stream;
  no controller stack. Reachable shortly after RViz2 visualization works.
- **Planning + execution** additionally requires a real
  `controller_manager` advertising `FollowJointTrajectory` actions for the
  joint groups MoveIt 2 plans for. RZ/V2H has CR8 actuator control with
  bespoke firmware — bridging that to ros2_control is a substantial Phase
  6+ effort and is not scheduled.

### Nav2

- Nav2 expects `/odom` and `/tf` continuously, plus at least one perception
  sensor for the costmap (depth camera or LiDAR). The active_track_detector
  YOLOv8 pipeline does NOT count — Nav2 wants raw range data, not detections.
- `/cmd_vel` is the canonical Nav2 output. The platform already publishes it
  from `wl_follower` and the Phase 4 `cmd_bridge` will consume it.
  [wl_chassis_interfaces.md §Architecture summary](wl_chassis_interfaces.md#architecture-summary)
  makes `/cmd_vel` the only canonical CA55 command surface; that aligns
  with Nav2 expectations.

### rosbag2 record / replay

- Phase 3.5's main contribution to rosbag2 readiness is **shipping
  `rzv2h_chassis_msgs`** as a normal colcon-installable package. A developer
  who wants to replay a bag on a workstation can `colcon build
  rzv2h_chassis_msgs` from the platform repo and have the types resolve.
- **Constraint**: cross-version replay (bag recorded with V1, replayed with
  V2 of `rzv2h_chassis_msgs/CmdBody`) is **not supported** — see
  [ADR-003 `CmdBody` ABI evolution](adr/003-cmdbody-abi-evolution.md).
  Breaking changes ship as a new message (`CmdBodyV2.msg`), not a silent
  schema bump.
- **Static TF in bags**: Nav2 + RViz2 expect `/tf_static` to be available
  whenever the bag plays. `robot_state_publisher` advertises with
  TRANSIENT_LOCAL durability, so a bag that records `/tf_static` will replay
  it correctly to late-joining subscribers. Bag recording configs must
  include `/tf_static` explicitly.

### tf2

- The platform's `/tf` story is fully **CA55-owned**. CR8 publishes raw
  `/odom` (Odometry); a CA55 `odom_to_tf` bridge converts it to a TF message;
  `robot_state_publisher` adds joint-derived transforms from URDF + `/joint_states`.
- See [coordinate_frames.md](coordinate_frames.md) for the full REP-105
  frame tree.

### Diagnostics & lifecycle

- `/diagnostics` (diagnostic_msgs/DiagnosticArray, RELIABLE, 1 Hz) is the
  aggregation surface. CR8 emits a chassis-heartbeat DiagnosticStatus entry
  with `name="chassis_heartbeat"`. CA55 nodes (detector, tracker, follower)
  will publish their own statuses in later phases.
- Lifecycle nodes are deliberately **not adopted in Phase 3.5**. Nav2's
  `lifecycle_manager_navigation` orchestrates lifecycle nodes; until we
  bring up Nav2 we don't pay the lifecycle complexity tax. Migration is a
  later phase, not an ABI break.

## What this phase ships

- **B1 resolved**: `rzv2h_chassis_msgs` package shipped with the
  `CmdBody.msg` ABI and the
  [ADR-003 evolution policy](adr/003-cmdbody-abi-evolution.md).
- **Contracts locked**: per-topic QoS, frame_id, and rate spec for
  `/cmd_vel`, `/wl/in/cmd_body`, `/odom`, `/joint_states`, `/diagnostics`,
  `/tf`, `/tf_static`. See [wl_chassis_interfaces.md](wl_chassis_interfaces.md).
- **Frame tree locked**: see [coordinate_frames.md](coordinate_frames.md).

## Phasing of the blockers

Blocker closure is split across phases:

- **Phase 3.5** — closed **B1** by shipping `rzv2h_chassis_msgs`.
- **Phase 4** — landed the CA55 bridges (`rzv2h_chassis_bridge` with
  `cmd_bridge_node` + `odom_to_tf_node`). Broadcasts `odom → base_footprint`
  on `/tf` once a `/odom` source exists.
- **Phase 5A** — shipped an **opt-in** static `base_footprint → base_link` TF
  (`static_transform_publisher` in `chassis_bridge.launch.py`,
  `enable_base_footprint_tf=false` by default). This completes the CA55-side
  TF chain `odom → base_footprint → base_link` for standing-posture bring-up.
  **B4 is a shipped capability** — closed only in deployments that explicitly
  enable the flag; full no-flag closure needs the Phase 5B URDF +
  `robot_state_publisher` path. Phase 5A also added the `use_ros_now_stamp`
  bring-up workaround (TF restamp only — see RViz2 note above) and the CR8
  uXRCE-DDS implementation guide in
  [wl_chassis_interfaces.md](wl_chassis_interfaces.md).
- **Phase 5B** — owns the CR8 uXRCE-DDS client publishing `/odom` +
  `/joint_states` (with `child_frame_id="base_footprint"` and CA55-synced
  `header.stamp`), the URDF root move to `base_footprint` +
  `robot_state_publisher`, and the `/diagnostics` `chassis_heartbeat`
  publisher. **Closes B2, B3, B5** and the no-flag remainder of B4. Until
  Phase 5B lands, real `/odom` + `/joint_states` do not exist and Nav2 EKF /
  rosbag2 timelines remain unsupported.

## What this matrix does NOT cover yet

- No Nav2 / MoveIt 2 launch files. No SRDF. No ros2_control config.
- No lifecycle node migration.
