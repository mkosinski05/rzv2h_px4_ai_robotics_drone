# Documentation index — rzv2h-platform

This is the entry point for platform documentation. Files are numbered
`D00–D11` for ordering and external reference only; filenames stay
descriptive (no on-disk rename) so existing cross-links keep working.

ADRs live under [`adr/`](adr/README.md).

## Reading order

| ID | File | Purpose | Audience | Phase / status |
|---|---|---|---|---|
| D00 | [README.md](README.md) | This index. Start here. | Anyone landing in `docs/`. | n/a |
| D01 | [interfaces.md](interfaces.md) | Platform-wide topic + interface contracts (drone + WL). Topic names, QoS, units, frames, sign conventions, ABI rules. | Anyone wiring a node into the ROS 2 graph. | Living spec (last update: Phase 3.5 round-6). |
| D02 | [safety.md](safety.md) | Failsafe ownership, motor-stop chains, command-limit clamps, who-owns-what across CA55/CR8. | Anyone touching motion or command paths. | Stable. |
| D03 | [rpmsg_abi.md](rpmsg_abi.md) | OpenAMP / RPMsg shared-memory ABI between CA55 and CR8 (channel layout, service names, message framing). | CR8 firmware + CA55 agent maintainers. | Stable. |
| D04 | [coordinate_frames.md](coordinate_frames.md) | REP-105 frame tree (`map → odom → base_footprint → base_link → URDF`), REP-103 axes, broadcaster ownership. NED↔ENU at PX4 boundary. | Anyone publishing/consuming `/tf`, URDF authors. | Phase 3.5 round-6 lock. |
| D05 | [wl_chassis_interfaces.md](wl_chassis_interfaces.md) | Canonical WL CA55↔CR8 chassis contract: `/cmd_vel`, `/wl/in/cmd_body`, `/odom`, `/joint_states`, `/diagnostics`, `/tf`. QoS, frames, watchdog rules, `AiCommandPacket → CmdBody` migration table, uXRCE-DDS Option A profile. | Phase 4 (CA55 bridges) + Phase 5 (CR8 client) implementers. | Phase 3.5 round-6 contract lock. |
| D06 | [ros2_ecosystem_compat.md](ros2_ecosystem_compat.md) | Nav2 / MoveIt 2 viz / MoveIt 2 plan-ctrl / RViz2 / rosbag2 readiness matrix and blockers (B1–B5). | Roadmap consumers, integrators. | Phase 3.5 round-6. |
| D07 | [wl_transport_decision.md](wl_transport_decision.md) | WL Option A (uXRCE-DDS over RPMsg) vs Option B (rclc) ADR + uXRCE-DDS profile selection. | CR8 firmware + transport reviewers. | Accepted (Option A). |
| D08 | [cr8_runtime_options.md](cr8_runtime_options.md) | CR8 runtime profile trade-offs: Profile A (uXRCE-DDS direct) vs Profile B (micro-ROS rclc). | CR8 firmware reviewers. | Reference. |
| D09 | [hil_real_hardware_flow.md](hil_real_hardware_flow.md) | HIL simulator vs real-hardware command path; `"rpmsg-hil"` legacy endpoint vs Phase 4/5 production transport. | HIL / SIL integrators. | Reference. |
| D10 | [model_versioning.md](model_versioning.md) | DRP-AI model artifact versioning, ONNX → DRP-AI translator output, on-board layout. | DRP-AI model authors. | Stable. |
| D11 | [package-ownership.md](package-ownership.md) | Which repo owns which ROS 2 package, migration source → target paths, phase per package. | Anyone moving a package between repos. | Living (last update: Phase 3.5). |

## ADRs

See [adr/README.md](adr/README.md) for the architecture-decision-record
list.

- **ADR-003** (accepted) — [`adr/003-cmdbody-abi-evolution.md`](adr/003-cmdbody-abi-evolution.md)
  — `rzv2h_chassis_msgs/CmdBody` ABI evolution policy.
- **ADR-001, ADR-002** are currently prose in
  [interfaces.md](interfaces.md) and
  [wl_chassis_interfaces.md](wl_chassis_interfaces.md); formal `adr/001`
  / `adr/002` files can be added later if needed.

## How to keep this index honest

When you add or rename a doc under `docs/` (top-level), add a row above
or update the existing row. When you add an ADR under `docs/adr/`,
update [adr/README.md](adr/README.md). Round-6+ verification greps
check that every `docs/*.md` and `docs/adr/*.md` appears in its index.
