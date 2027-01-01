# rzv2h-platform

Shared platform repository for Renesas RZ/V2H robot projects.

Provides the common **Bridge**, **Muscle port**, and **Brain** layers used across
drone, wheel-legged, and future RZ/V2H-based robots.

---

## Architecture

```
CA55 (Linux / ROS2 Jazzy)          CR8 (FreeRTOS)
────────────────────────           ──────────────
Brain: ca55/app/                   Muscle: src/app/ (per project)
  perception  ──┐                  cr8/freertos-port/portable/ (shared)
  gesture     ──┤
  follow      ──┤
  bringup     ──┘
        │
        │  Bridge: ca55/agent/ + cr8/
        │    ca55/agent/core   ← CustomXRCEAgent (RPMsg transport + RPC server)
        │    ca55/agent/ai     ← V4L2/PreRuntime/UDP glue; model logic from rzv_yolov8
        │    ca55/agent/plugins← opt-in: ENABLE_POSE, ENABLE_HAND, ENABLE_GST, ENABLE_OBSTACLE
        │    cr8/openamp/      ← OpenAMP_RPMsg_cfg.h, rsc_table.c
        │    cr8/runtime/      ← platform_info, mpu_region_table, hal_entry
        │
        └──── OpenAMP / RPMsg (0x43000000, 8 MB SDRAM) ────────────┘
              ch0: RPC  |  ch1: XRCE-DDS  |  ch2: Logger
```

---

## Repository Layout

> **App catalog.** The platform is the single owner of the app-processor (CA55 "Brain")
> application catalog, namespaced under **`ca55/app/`** (layout Phase F2):
> `ca55/app/common/**` (shared-only) and `ca55/app/products/<product>/**` (product-specific,
> deps declared in `products/<product>.yaml`). SoC portability lives in repo-root `targets/`;
> per-product node selection uses **bringup metapackages** built via
> `tools/build.sh --product <p> --component ros`. See
> [docs/package-ownership.md](docs/package-ownership.md) for the boundary, mapping, and phases.

> **Note on package names:** the layout below shows the **Phase 6 target names**
> (`rzv2h_*`). During Phase 2–5 migration, packages keep their original names
> (`active_track_msgs`, `active_track_detector`, `px4_follower`, etc.).
> See [docs/package-ownership.md](docs/package-ownership.md) for the full
> current-name → target-name mapping and the phase when each rename happens.

```
rzv2h-platform/
├── ca55/                   CA55 (Linux "Brain") side
│   ├── agent/              CustomXRCEAgent (Renesas / eProsima fork)
│   │   ├── core/           RPMsg transport + plugin hooks (always compiled)
│   │   ├── ai/             Glue layer: V4L2 capture + PreRuntime wrapper + UDP output
│   │   │                   (model inference logic lives in renesas-rdk/rzv_yolov8,
│   │   │                    not duplicated here)
│   │   └── plugins/        Product plugins (drone: RPC server + AI; wl: reset_epoch ON)
│   └── app/                ROS2 Jazzy application catalog
│       ├── common/         shared-only packages (ros/, ai/, systemd/ templates)
│       └── products/       product-specific packages (drone/, wl/)
│
├── cr8/                    CR8 (FreeRTOS "Muscle") side — shared firmware infra
│   ├── openamp/            RPMsg config, resource table (identical across products)
│   ├── runtime/            platform_info, MPU table, syscalls, rzv2_rproc
│   ├── freertos-port/      Cortex-R8 FreeRTOS assembly port (shared, identical)
│   ├── debug/              first-party debug helpers (rzv2h_cr8_debug.h)
│   └── dds/                Micro-XRCE-DDS-Client consumption helper (cmake)
│
├── shared/                 Cross-core (CA55 ↔ CR8) contracts
│   ├── contracts/          wl_xrce_contract.json
│   └── rpc/                openamp_rpc_wire.h (RPC wire ABI, single source)
│
├── third_party/            Vendored upstream (Micro-XRCE-DDS-{Agent,Client}, segger_rtt)
│
├── models/                 DRP-AI model metadata (binaries stored externally)
│   └── yolov8s_pose_wo_post/v1.0.0/model.lock.yaml
│
├── products/               Product build/deploy adapters (drone.yaml, wl.yaml)
├── targets/                SoC target metadata (rzv2h_ca55_cr8.yaml)
├── tools/                  build.sh + gate scripts (ABI/memmap/parity guards)
│
├── docs/                   Interface and safety contracts
│   ├── interfaces.md       Topic names, QoS, units, frame conventions
│   ├── rpmsg_abi.md        RPMsg memory map, versioning, handshake
│   ├── safety.md           Failsafe ownership, state machines, banned patterns
│   └── model_versioning.md Artifact versioning rules and deploy checklist
│
├── manifests/              vcstool workspace manifests
│   ├── drone.repos
│   └── wl.repos
│
└── .github/workflows/      CI jobs
    ├── platform-alone.yml
    ├── drone-contract-check.yml
    └── wl-contract-check.yml
```

---

## Quick Start

### First-time setup (one command)

On a new machine, run the platform bootstrap to verify the dev/verify environment (toolchains,
cross-build image, device-tree compiler) and confirm the CR8 dynamic-reload tooling is ready:

```bash
./bootstrap.sh                 # check host prerequisites + print quickstart
./bootstrap.sh board <IP>      # set up a board for verify, incl. CR8 dynamic reload (no CA55 reboot)
```

It reports anything MISSING with how to install it. The CR8 reload bundle lives in
[ca55/cr8_rproc_debug/](ca55/cr8_rproc_debug/README.md).

### Import into a robot workspace

The manifests in this repo are **reference templates**. The authoritative manifest
lives in each robot repo (pinned to a release tag or SHA). For first-time setup:

```bash
# 1. Clone platform first:
git clone git@github.com:chungnguyent/rzv2h-platform.git src/rzv2h-platform

# 2. Import remaining repos using the template manifest:
vcs import src < src/rzv2h-platform/manifests/drone.repos   # drone
# or
vcs import src < src/rzv2h-platform/manifests/wl.repos      # WL

# 3. Copy the manifest into your robot repo and pin for production:
cp src/rzv2h-platform/manifests/drone.repos drone.repos
# The template pins version: v0.1.0 — verify it, or bump to the desired release tag or SHA
```

### Build (drone skill set)

```bash
# Phase 3-5: packages still have original names
colcon build \
  --base-paths src/rzv2h-platform/ca55/app/common/ros src/project_specific \
  --packages-up-to active_track_detector active_track_tracker active_track_selector \
                   px4_follower gesture_controller active_track_bringup

# Phase 6+: after rename
colcon build \
  --base-paths src/rzv2h-platform/ca55/app/common/ros src/project_specific \
  --packages-up-to rzv2h_follow_px4 rzv2h_bringup
```

### Build (WL skill set)

```bash
# Phase 3-5: packages still have original names
colcon build \
  --base-paths src/rzv2h-platform/ca55/app/common/ros src/project_specific \
  --packages-up-to active_track_detector active_track_tracker active_track_selector \
                   wl_follower

# Phase 6+: after rename
colcon build \
  --base-paths src/rzv2h-platform/ca55/app/common/ros src/project_specific \
  --packages-up-to rzv2h_follow_twist rzv2h_bringup
```

---

## Agent Plugin Flags

```cmake
# In your project's agent_config/CMakeLists.txt:
set(ENABLE_POSE      ON)   # YOLOv8s-pose keypoints → UDP 50012 (drone)
set(ENABLE_HAND      ON)   # Hand landmark 21kpt → UDP 50011 (drone)
set(ENABLE_GST       ON)   # GStreamer H.264 video stream (drone)
set(ENABLE_OBSTACLE  OFF)  # Obstacle avoidance packet → UDP 50010 (WL)
```

---

## Architecture notes (read before changing CR8 ↔ CA55 plumbing)

- **OpenAMP / RPMsg is a transport, not a topic system.** Channels (ch0=RPC,
  ch1=uXRCE-DDS, ch2=Logger) are bound to `/dev/rpmsgN` character devices.
  Topics, when present, live in the layer *above* the transport.
- **Each CR8 runtime keeps its native event/topic model.** We do not impose a
  single in-process bus across PX4 and the WL app.
- **PX4 uses uORB + the PX4-bundled uXRCE-DDS client.** Do not wrap PX4 with
  micro-ROS rclc — PX4 already serializes uORB to DDS-XRCE and its failsafe
  model depends on the bundled client.
- **WL may use internal queues + uXRCE-DDS OR micro-ROS rclc** (decision open).
  Today WL uses a custom HilBridge / RPMsg + FreeRTOS queue path.

See:
- [HIL / Real-Hardware flow](docs/hil_real_hardware_flow.md)
- [CR8 runtime options (PX4 vs WL)](docs/cr8_runtime_options.md)

---

## Contracts

Full reading order with audience + status lives in
**[docs/README.md](docs/README.md)**. ADRs are listed in
[docs/adr/README.md](docs/adr/README.md).

Key entry points before changing any interface:

- [Documentation index](docs/README.md) — all platform docs (D00–D11)
- [Interface contracts](docs/interfaces.md) — topic names, QoS, units, frame IDs
- [WL chassis interfaces](docs/wl_chassis_interfaces.md) — canonical CA55↔CR8 chassis contract
- [Coordinate frames](docs/coordinate_frames.md) — REP-105 frame tree, REP-103 axes
- [ROS 2 ecosystem readiness](docs/ros2_ecosystem_compat.md) — Nav2 / MoveIt / RViz / rosbag2 matrix
- [RPMsg ABI](docs/rpmsg_abi.md) — memory map, versioning, handshake
- [Safety & failsafe](docs/safety.md) — ownership, state machines, banned patterns
- [Model versioning](docs/model_versioning.md) — artifact versioning and deploy rules
- [ADR-003 — CmdBody ABI evolution policy](docs/adr/003-cmdbody-abi-evolution.md)

---

## CI

| Job | Phase | Purpose |
|-----|-------|---------|
| `platform-alone` | 0+ | Docs contract files present + cr8/ + ca55/ directory structure |
| `drone-contract-check` | 1–2 | Drone contracts exist + manifest present (no colcon build yet) |
| `wl-contract-check` | 1–2 | WL contracts exist + manifest present (no colcon build yet) |
| `drone-integration` *(Phase 3+)* | 3+ | Full `colcon build --packages-up-to rzv2h_follow_px4` |
| `wl-integration` *(Phase 3+)* | 3+ | Full `colcon build --packages-up-to rzv2h_follow_twist` |

---

## Migration Status

| Phase | Status | Description |
|-------|--------|-------------|
| 0 | ✅ Done | Contract documents + vcstool manifests |
| 1 | ✅ Done | CI skeleton + repo structure + README |
| 2 | 🔲 Next | Move bridge files (openamp, runtime) from drone repo |
| 3 | 🔲 | Move perception packages; both projects build from shared repo |
| 4 | 🔲 | Extract `rzv2h_follow_core` (pure C++ + unit tests) |
| 5 | 🔲 | Move follower packages; unified `rzv2h_bringup` |
| 6 | 🔲 | Package renames + compatibility shims |

---

## Hardware Target

| Core | Role |
|------|------|
| CA55 × 4 (1.8 GHz, ARMv8-A) | Linux 6.x + ROS2 Jazzy + DRP-AI |
| CR8 × 1 (800 MHz, ARMv8-R) | FreeRTOS + application firmware |
| DRP-AI | NPU: ONNX opset-18 inference (≤30 ms/frame target) |
| IPC | OpenAMP / RPMsg at `0x43000000`, 8 MB SDRAM |
