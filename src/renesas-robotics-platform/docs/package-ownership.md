# Package Ownership — rzv2h-platform (app catalog)

> ⚠️ **STATUS (2026-06-08):** the migration is DONE — the tables below showing `active_track_msgs`,
> `gesture_msgs`, `ca55_stack/ros2_ws`, or flat `ros/` as active/pending are SUPERSEDED. Current reality:
> msgs are capability-named (`rzv2h_perception_2d_msgs` / `rzv2h_human_pose_msgs` / `rzv2h_hri_msgs` +
> drone-product `drone_gesture_msgs`); `active_track_msgs`/`gesture_msgs`, `ca55_stack`, and flat `ros/`
> are REMOVED; all ROS lives under `app/{common,products/<p>}/ros`. See docs/MIGRATION_STATUS.md banner +
> docs/interfaces.md §7 for the shipped capability ABI.
>
> Source of truth for where each app-processor (CA55 "Brain") component lives now, where it
> lands after migration, and the migration action. Update this table before any move.
>
> **Boundary (locked):** the platform owns the **whole app catalog**, namespaced:
> - `ca55/app/common/**` — shared-only; must build with **no** product-exclusive stack
>   (no `px4_msgs` / MAVLink / Gazebo / WL firmware source).
> - `ca55/app/products/<product>/**` — product-specific; may depend on product-exclusive stacks
>   **only when declared** in `products/<product>.yaml` (enforced by
>   `tools/check-ros-product-deps.py`).
>
> Migration is **additive** (copy, never `git mv`) through a compat window; the product repo
> then bumps its platform pin, switches paths, and deletes its local copy; an old platform
> path is `COLCON_IGNORE`d only after both products switch, and dropped in a later cleanup PR.
> See the approved plan for the full phase sequence and the 3-repo directory contract.
>
> **Phase 1.5 scope (Option B — locked).** Product-repo **firmware-tree normalization**
> (`px4`→`firmware/px4`, CR8 `src/`→`firmware/cr8/`, `src/app`→`firmware/cr8/app`,
> `wheel_legged_urdf_pkg`→`simulation/ros/`) and **submodule-path standardization**
> (`src/rzv2h-platform`→`platform/rzv2h-platform`) are **NOT done as part of this CA55 unification** —
> they are a SEPARATE, later, explicitly-gated "repo restructure" effort. They carry high blast
> radius (drone `CMakeLists.txt` ~153 path refs, e2studio/FSP regen, `px4` + nested submodule moves)
> and zero benefit to Phases 2–9. The **submodule path is product-defined**; current repos use
> `src/rzv2h-platform`, and `tools/build.sh` adapts to it (no move required). `products/<p>.yaml`
> therefore points at **current real paths** (drone px4_msgs vendored at
> `ca55_stack/ros2_ws/src/px4_msgs`; WL `WL_APP_ROOT=src/app`).

---

## Brain Layer (ROS2 packages)

| Package | Current location | Target (platform) | Phase | Action |
|---------|------------------|-------------------|-------|--------|
| `active_track_msgs` | platform `ros/` (already migrated) | `ca55/app/common/ros/msgs/` | 3 | Regroup (copy); Phase 9 rename → `rzv2h_perception_msgs` |
| `gesture_msgs` | platform `ros/` | `ca55/app/common/ros/msgs/` | 3 | Regroup |
| `rzv2h_chassis_msgs` | platform `ros/` | `ca55/app/common/ros/msgs/` | 3 | Regroup (platform-named; owns `CmdBody.msg`) |
| `active_track_detector` | platform `ros/` | `ca55/app/common/ros/perception/` | 3 | Regroup; Phase 9 rename → `rzv2h_detect` |
| `active_track_tracker` | platform `ros/` | `ca55/app/common/ros/perception/` | 3 | Regroup; Phase 9 rename → `rzv2h_track` |
| `active_track_selector` | platform `ros/` | `ca55/app/common/ros/perception/` | 3 | Regroup; Phase 9 rename → `rzv2h_select` |
| `rzv2h_follow_twist` | platform `ros/` | `ca55/app/common/ros/control/` | 3 | Regroup |
| `rzv2h_chassis_bridge` | platform `ros/` | `ca55/app/common/ros/control/` *(or `sense/` per role)* | 3 | Regroup |
| `rzv2h_follow_core` *(new)* | — | `ca55/app/common/ros/control/` | 4 | Extract pure `guidance.*` from drone `px4_follower/src/` |
| `gesture_bridge` | drone `ca55_stack/ros2_ws/src/` | `ca55/app/common/ros/sense/` | 6 | Copy **after** SHM header is platform-clean; Phase 9 rename → `rzv2h_pose_sense` |
| `gesture_classifier` | drone `ca55_stack/ros2_ws/src/` | `ca55/app/common/ros/sense/` | 6 | Copy after SHM clean; Phase 9 rename → `rzv2h_gesture_sense` |
| `rzv2h_shm` (header pkg) | drone `gesture_classifier/include/rzv2h_shm/` | `ca55/app/common/ros/sense/rzv2h_shm/` | 6 | Extract shared SHM ABI header into its own package |
| `px4_follower` | drone `ca55_stack/ros2_ws/src/` | `ca55/app/products/drone/ros/` | 5 | Copy (deps `px4_msgs` → product subtree, **not** shared); Phase 9 → `rzv2h_follow_px4` |
| `gesture_controller` | drone `ca55_stack/ros2_ws/src/` | `ca55/app/products/drone/ros/` | 5 | Copy (PX4 OFFBOARD; product subtree); Phase 9 → `rzv2h_gesture_ctrl_px4` |
| `qgc_track_bridge` | drone `ca55_stack/ros2_ws/src/` | `ca55/app/products/drone/ros/` | 5 | Copy. **Vendored MAVLink stays bundled in `qgc_track_bridge/include/mavlink/`** (build-time only, single consumer) — NOT extracted to `vendor/mavlink`; declared as `mavlink` in `products/drone.yaml` `external_non_ros` for the boundary guard. (`ca55/app/products/drone/vendor/` left empty.) |
| `wl_sil_node` | WL `ros2_ws/src/` | `ca55/app/products/wl/ros/` | 6 | Copy **after** CMake refactor to `WL_APP_ROOT`/`WL_SIM_DRIVERS_ROOT` cache vars |
| `wl_follower` | WL `ros2_ws/src/` | — (deprecated) | 5 | Duplicate of `rzv2h_follow_twist`; retire (consume platform) |
| `active_track_bringup` | drone `ca55_stack/ros2_ws/src/` | **folded → `rzv2h_bringup_drone`** | 5 | DONE: bug-fixed in Phase 2; its `active_track.launch.py` + `config/active_track.yaml` + the `demo_person_centering.launch.py` now live in `rzv2h_bringup_drone` so the drone closure is self-contained |
| `gesture_bringup` | drone `ca55_stack/ros2_ws/src/` | folded → `rzv2h_bringup_drone` | 6 | Fold with the gesture (sense) packages in Phase 6 |
| `wheel_legged_urdf_pkg` | WL `ros2_ws/src/` | WL repo (path unchanged) | — | Product-owned sim; stays in WL repo. Cosmetic move to `simulation/ros/` deferred to the repo-restructure effort |
| `px4_msgs` | drone `ca55_stack/ros2_ws/src/` (vendored) | drone repo (path unchanged) | — | Stays in drone repo; declared in `products/drone.yaml` as `source: vendored` at current path |

> **Product-switch tasks (when the drone repo bumps its platform pin & deletes local copies):**
> update `ca55_stack/systemd/start_active_track.sh` (and any unit) that reads
> `install/share/active_track_bringup/config/active_track.yaml` → it now lives at
> `share/rzv2h_bringup_drone/config/active_track.yaml`. Repoint `ros_base_paths` to
> `ca55/app/products/drone/ros` and stop building the old `ca55_stack/ros2_ws/src` copies.

### Selection metapackages (per product)
| Metapackage | Location | Phase | Role |
|-------------|----------|-------|------|
| `rzv2h_bringup_common` | `ca55/app/common/ros/bringup/` | 1 (skeleton) | shared node set; grown each phase |
| `rzv2h_bringup_drone` | `ca55/app/products/drone/ros/` | 1 (skeleton) | drone node set (common + PX4/QGC) |
| `rzv2h_bringup_wl` | `ca55/app/products/wl/ros/` | 1 (skeleton) | WL node set (common + WL) |

Selection = `colcon build --packages-up-to rzv2h_bringup_<product>` over the product's
`ros_base_paths` (from `products/<product>.yaml`). No C++ macros select packages.

---

## Shared non-ROS runtime (de-dup)

| Component | Current | Target | Phase | Action |
|-----------|---------|--------|-------|--------|
| DRP-AI runtime wrapper (`MeraDrpRuntimeWrapper` + `PreRuntimeV2H`, byte-identical) | was duplicated in `ca55/agent/ai/` **and** `active_track_detector/src/ai/` | `ca55/app/common/ai/rzv2h_drpai_runtime/` | **8a-i ✅** | DONE: extracted to a shared static lib (add_subdirectory); agent + detector + the `ai_camera_test`/`minimal_test` harness relink it; both local copies deleted |
| YOLO runtime + camera/streamer (`yolo_detector.*`, `camera_capture.*`, `image_streamer.*`, `draw_utils.h`) | DIVERGED between `ca55/agent/ai/` (pose/hand/GStreamer/obstacle superset) and the detector (object-only) | TBD | **8a-ii (deferred)** | NOT a byte de-dup — needs golden-output tests across pose+object modes before reconciling. Agent copy is the superset; keep both until then. |

**Acceptance:** no duplicated **DRP-AI runtime wrapper** in the **active app catalog** (`app/common/ai` + agent + `ca55/app/common/ros/.../active_track_detector` + the `ai_camera_test`/`minimal_test` harness) after 8a-i (done). The legacy flat `ros/` (incl. `ros/active_track_detector/src/ai/`'s additive-compat-window wrapper copy) was **removed in the post-7c cleanup** once both products switched to `app/...` — all 8 flat packages were duplicated under `app/common/ros`. YOLO/camera/streamer reconciliation (8a-ii) and the `rzv2h_shm` agent-side fold remain deferred follow-ups.

---

## systemd taxonomy (Phase 7b)

| Class | Home | Examples | Rendered? |
|-------|------|----------|-----------|
| common template | `ca55/app/common/systemd/*.service.in` | `custom_xrce_agent.service.in` | yes — `tools/render_systemd.py` fills `@VAR@` from `products/<p>.yaml systemd_vars` |
| product unit | `ca55/app/products/<product>/systemd/` (moved at 7c) | `px4-follower.service`, `ros2-active-track.service`, `ros2-gesture.service` (drone) | no — static |
| board/network unit | **product repo** (board-specific) | `udhcpc-wlu1.service`, `custom_xrce_agent.service.d/` drop-ins | no — stays product-side |

Phase 7b ships the common agent template + renderer (dry-run, verified functionally equivalent to each
product's current `custom_xrce_agent.service`). Product/board unit relocation + on-board install happen
at the 7c product cutover.

## Bridge / Agent / FreeRTOS

`ca55/agent/`, `cr8/{openamp,runtime,freertos-port}/`, `third_party/Micro-XRCE-DDS-Agent` (layout
Phase F1/F2 re-home). The **agent** is unified (`core/` = common, `plugins/<product>` = product, `-DRZV2H_PRODUCT`).

**Bridge runtime + FreeRTOS port are only HALF done — the canonical files exist in platform, but
the products do not yet consume them (Track B below).** Accurate status:

| Layer | Platform | Drone | WL |
|-------|----------|-------|----|
| `cr8/freertos-port/` | canonical (+ `rzv2h_attach_freertos_posix`) | ❌ still uses local `src/freertos_posix` | ✅ consumes platform |
| `cr8/runtime/` | canonical (hal_entry, mpu_region_table, platform_info, rzv2_rproc, syscalls) | ❌ local `src/runtime` | ❌ local `src/runtime` |

### Track B — Bridge/Muscle (CR8) consolidation (codex-gated; OFF the CA55 ROS critical path)
Real de-duplication of CR8 firmware files. **Not** the cosmetic firmware-tree normalization Option B
descoped. `rzv2_rproc.c`/`syscalls.c`/MPU/startup are safety/IPC-critical → reversible, board-gated,
one product at a time. **Sequencing:** start only after Phase 2 + first Phase 3 additive copy are green;
runs in parallel with later CA55 phases; never blocks Phase 3.

| Step | Action | Gate |
|------|--------|------|
| B1 | Drone consumes platform `freertos-port` — **stop compiling local `src/freertos_posix`, keep it as fallback until board gates pass** (delete only in B4); **keep `FreeRTOSCustomConfig.h` product-local + force-included** (PX4 config, not shareable) | drone firmware builds; board: CR8 boots, `/dev/rpmsg*`, PX4 stdout via RTT, commander/ekf2/mavlink/uxrce alive |
| B2 | Platform merges `rzv2_rproc.c` + `syscalls.c` **superset** behind `CONFIG_PX4_ENABLED`/`CONFIG_WL_ENABLED`/`CONFIG_RPMSG_LOGGER`; verify `mpu_region_table.c` + `platform_info.c/h` memory-map identity. No product switch yet | platform merge PR; both supersets compile under each config |
| B3 | Switch ONE product at a time to platform `cr8/runtime` sources (local files present but not compiled) | per-product board gate (RPMsg loopback, endpoint exchange, syscall/file paths if syscalls changed) |
| B4 | Cleanup local copies **only after both boards pass gates twice** | — |

**Stays product-local (NOT shared now):** drone `main_task_entry.c`, `rzv_runtime_stats.c`,
`FreeRTOSCustomConfig.h`, PX4 startup/time/board glue; WL `rpmsg_demo.c`, `rzv_mem_telemetry.c/h`,
`sys_init.c`. **`hal_entry.c` stays product-local** until WL SharedLog/assert/stack-overflow
diagnostics are preserved via weak hooks/config (drone/platform hal_entry is PX4-shaped).

---

## Models

| Item | Policy | Phase |
|------|--------|-------|
| Export scripts | `tools/drpai/{compile_model.sh,cut_onnx_model.py,fetch_model.py,patch_base_addr.py}` | 8b |
| Metadata/config/lock | committed: `models/<name>/vX/{model.lock.yaml,preprocess.json,postprocess.json,README.md}` | 8b |
| Compiled binaries | `models/**/artifacts/<target>/**` — **git-ignored, fetched** by `fetch_model.py` (URI+sha256) | 8b |
| Drone copy of WL artifacts | **retired** — `third_party_bin/README.md` → points at `fetch_model.py` | 8b |

---

## Migration Rules
1. **Additive — copy, never `git mv`.** Copy to `app/...`; product PR switches pin + paths and
   deletes its local copy; `COLCON_IGNORE` the old platform path only after both products switch;
   drop it in a later cleanup PR. Rollback = revert the product pin bump.
2. **No rename during move.** Phases 1.5–8 keep original package names; renames happen in Phase 9.
3. **No unrelated logic changes during a move.** Bugfixes go in the origin repo first
   (see Phase 2), then the fixed version migrates.
4. **Update include paths / `exec_depend`s atomically** within the move PR.
5. **CI green throughout.** Each phase ends with `--mode schema` (platform) + `--mode resolved`
   (product), `check-ros-product-deps.py`, `check-colcon-base-paths.py`, and the affected
   product's `--packages-up-to rzv2h_bringup_<product>` build all passing, plus a board gate.
