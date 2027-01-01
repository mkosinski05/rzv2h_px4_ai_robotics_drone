# Coordinate frames — rzv2h-platform

This document is the platform-level frame tree spec. It enumerates every
frame ID a CA55 ROS 2 node may publish or look up, fixes axis conventions
per REP-103, and specifies who broadcasts each transform on `/tf` vs
`/tf_static`.

This is a Phase 3.5 **contract**: not every transform is published at
runtime yet (see [ros2_ecosystem_compat.md](ros2_ecosystem_compat.md) for
status). Phase 5 lands the runtime publishers; Phase 3.5 prevents drift
between products by locking the spec first.

## Scope and conventions

- **REP-103** governs axis directions. For ground (wheel-legged) chassis:
  body frame x forward, y left, z up. Yaw positive = turn left (CCW from
  above).
- **REP-105** governs the `map` → `odom` → `base_link` chain. For ground
  chassis with a planar projection requirement (WL and any future Nav2
  consumer), insert `base_footprint` between `odom` and `base_link`:
  `map` → `odom` → `base_footprint` → `base_link`. See the frame tree
  section below.
- **NED↔ENU**: PX4 (drone) uses NED internally. Bridges at the PX4 boundary
  convert to/from ENU/REP-103 for any ROS 2 consumer. The chassis (WL) does
  NOT use NED anywhere on the ROS 2 side.

## Frame tree (REP-105 + URDF chain)

```
map (optional; populated by SLAM/AMCL)
└── odom                              [planar pose source from /odom]
    └── base_footprint                [planar projection on ground; Nav2 robot_base_frame]
        └── base_link                 [robot body origin; carries z-offset + roll/pitch]
            ├── imu_link              [IMU mount; static from URDF]
            ├── left_wheel_link       [revolute joint; URDF]
            ├── right_wheel_link      [revolute joint; URDF]
            ├── left_front_joint_link [WL leg joint; URDF]
            ├── left_back_joint_link  [WL leg joint; URDF]
            ├── right_front_joint_link[WL leg joint; URDF]
            ├── right_back_joint_link [WL leg joint; URDF]
            └── camera_optical_frame  [front camera; static from URDF]
                └── (REP-103 optical axis: z forward, x right, y down)
```

**Key placement decisions (REP-105 conformant, Phase 3.5 round-6 lock):**

- `base_footprint` is the **planar projection of the chassis on the ground**.
  Its xy + yaw match `/odom`; its z is always 0 and roll/pitch are always 0.
  It is the **parent** of `base_link`, not a child.
- `base_link` is the **robot body origin** and carries the actual height
  (z-offset) and any tilt (roll/pitch) caused by leg posture or terrain.
  For a wheel-legged chassis with crouch/stand, the `base_footprint →
  base_link` transform is **dynamic** (z changes with posture). For a
  fixed-posture rigid chassis, the same transform is **static** in URDF.
- **Nav2 `robot_base_frame = base_footprint`** (not `base_link`). Costmap
  inflation and sensor heights then stay stable across posture changes.

For drone products the chain differs (uses `base_link` → `imu_link` only;
NED conversion at PX4 boundary). See drone-specific docs in
`docs/projects/drone/` when those land.

## Frame ID table

| Frame ID | Parent | Source | Broadcaster | Topic | Updated |
|---|---|---|---|---|---|
| `map` | (root) | SLAM / AMCL (future) | Nav2 (`amcl` or `slam_toolbox`) | `/tf` | irregular (relocalization) |
| `odom` | `map` (when localized) | future SLAM | Nav2 | `/tf` | at relocalization |
| `base_footprint` | `odom` | `odom_to_tf` bridge (CA55, derived from CR8 `/odom`) | `odom_to_tf` (lands in Phase 4) | `/tf` | 50 Hz |
| `base_link` | `base_footprint` | URDF (fixed-posture chassis) OR posture controller (dynamic z) | **Phase 5A** (opt-in): `static_transform_publisher` via `chassis_bridge.launch.py` (`enable_base_footprint_tf=true`, fixed standing-pose z-offset, `/tf_static`) → **Phase 5B**: `robot_state_publisher` (from URDF fixed joint after URDF root moved to `base_footprint`, `/tf_static`) → **Phase 6**: posture controller node (dynamic, `/tf`) | `/tf_static` (Phase 5A/5B, fixed) or `/tf` (Phase 6, dynamic) | once (Phase 5A/5B) or per-posture-update (Phase 6) |
| `imu_link` | `base_link` | URDF | `robot_state_publisher` | `/tf_static` | once |
| `left_wheel_link` | `base_link` | URDF + `/joint_states` | `robot_state_publisher` | `/tf` | per joint update (≤50 Hz) |
| `right_wheel_link` | `base_link` | URDF + `/joint_states` | `robot_state_publisher` | `/tf` | per joint update |
| `*_joint_link` (WL legs ×4) | `base_link` | URDF + `/joint_states` | `robot_state_publisher` | `/tf` | per joint update |
| `camera_optical_frame` | `base_link` | URDF | `robot_state_publisher` | `/tf_static` | once |

**Key rule.** Static URDF transforms (`imu_link`, `camera_optical_frame`,
and `base_footprint → base_link` on fixed-posture builds) are published
exactly once on `/tf_static` with `TRANSIENT_LOCAL` durability, so
late-joining subscribers (RViz2 launched after `robot_state_publisher`)
still receive them. See [wl_chassis_interfaces.md](wl_chassis_interfaces.md)
for QoS details.

**WL URDF status (Phase 5A).** The WL URDF currently roots at `base_link`
and does NOT yet declare a `base_footprint` link or the `base_footprint →
base_link` joint.

- **Phase 4** ships `odom_to_tf_node` broadcasting `odom → base_footprint`
  only; there is still a TF gap below `base_footprint`.
- **Phase 5A** ships an opt-in `static_transform_publisher` node in
  `chassis_bridge.launch.py` (`enable_base_footprint_tf=true`,
  `base_link_z_offset=0.3`). When enabled, this closes the TF gap for
  standing-posture RViz2 bring-up using a fixed z-offset. This transform
  is broadcast on `/tf_static` with TRANSIENT_LOCAL durability.
  **Do NOT enable if the robot URDF already declares a `base_footprint →
  base_link` fixed joint and `robot_state_publisher` is running** — that
  would produce a duplicate TF that tf2 rejects silently.
- **Phase 5B** will update the URDF to root at `base_footprint` and use
  `robot_state_publisher` to broadcast the static `base_footprint →
  base_link` joint (at the **measured standing-pose angle**, NOT zero).
  When Phase 5B lands, set `enable_base_footprint_tf=false` in the launch.
- **Phase 6** replaces the static transform with a posture controller node
  for dynamic crouch/stand tracking.

## Who publishes what — direction of authority

- **CR8 firmware**: publishes raw sensor data only. For the chassis that
  is `/odom` (nav_msgs/Odometry, with `header.frame_id="odom"` and
  `child_frame_id="base_footprint"`) and `/joint_states`
  (sensor_msgs/JointState). CR8 **never** publishes `/tf` or `/tf_static`
  directly. Keeping CR8 out of the transform graph minimizes the CR8
  wire contract and avoids duplicate transforms when
  `robot_state_publisher` is also running.
- **CA55 `odom_to_tf` bridge** (Phase 4): subscribes `/odom`, broadcasts
  the `odom → base_footprint` transform on `/tf` (planar projection).
  Does NOT broadcast `base_footprint → base_link`.
- **CA55 `robot_state_publisher`**: reads the URDF and `/joint_states`,
  publishes all joint-driven transforms on `/tf` plus all static URDF
  transforms on `/tf_static`. For fixed-posture WL builds, the URDF
  declares `base_footprint → base_link` as a static joint and
  `robot_state_publisher` broadcasts it on `/tf_static`. For dynamic
  posture (Phase 5+), a separate posture node owns `base_footprint →
  base_link` on `/tf`.
- **CA55 SLAM / AMCL** (future, Phase 6+): publishes `map`→`odom` on
  `/tf` based on localization output.

## REP-103 axis specifics

For any chassis publishing in `base_link` or `base_footprint` (both share
the same xy + yaw convention; they differ only in z + roll/pitch):

| Axis | Direction | Sign convention |
|---|---|---|
| x | Forward (direction of nose / front of robot) | positive = forward |
| y | Left | positive = port side |
| z | Up | positive = up |
| roll | Rotation about x | positive = right side down (right-hand rule on x) |
| pitch | Rotation about y | positive = nose up |
| yaw | Rotation about z | positive = turn left (CCW viewed from above) |

For the camera optical frame (`camera_optical_frame`):

| Axis | Direction |
|---|---|
| x | right (in image) |
| y | down (in image) |
| z | forward (into scene) |

This matches `image_geometry` and OpenCV conventions. The platform's
detection pipelines (`active_track_detector`) produce bounding boxes in
pixel coordinates of the source image; if a future product back-projects
to 3D, it must use the `camera_optical_frame` not `base_link`.

## NED ↔ ENU at the PX4 boundary

The drone product (PX4 on CR8) uses NED (North-East-Down) internally and
PX4 messages (`px4_msgs/TrajectorySetpoint`, etc.) carry NED data. ROS 2
on CA55 uses ENU/REP-103. The conversion is performed inside the
PX4-specific follower nodes (`px4_follower`, future `rzv2h_follow_px4`),
NOT by the platform-shared bridges. See
`docs/interfaces.md` §3 for the existing NED↔ENU + REP-103 sign rules at
the drone boundary.

**The chassis (WL) products do not touch NED.** Every chassis topic is
REP-103 / REP-105 throughout.

## Frame ID stability rules

- Frame IDs in this document are **part of the platform ABI**. They are
  embedded in URDFs, bag files, RViz configs, and SLAM maps.
- Renaming a frame ID is a breaking change. It requires:
  - Updating every URDF that references it.
  - Updating every static TF broadcaster.
  - Bumping the platform release version.
  - Documenting the migration in the release notes.
- Adding a new frame is non-breaking if it's a leaf attached to an existing
  frame; no consumer is forced to look it up.

## Open items deferred to later phases

- **Sensor frames for Nav2 costmap**: when a depth camera or LiDAR is
  integrated, its `<sensor>_link` frame must be added to the URDF and
  this document. Phase 6+.
- **Multi-robot deployments**: would require frame ID namespacing
  (`<robot_ns>/base_link`). No platform rule yet.
- **Drone-specific frames**: documented separately under
  `docs/projects/drone/` when that subtree is created.
