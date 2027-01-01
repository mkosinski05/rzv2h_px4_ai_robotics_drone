# App-Catalog Unification — Status & Cutover Runbook

> ⚠️ **CURRENT STATUS (2026-06-08) — much of the "future/deferred" text below is now DONE; do not follow
> obsolete instructions.** Shipped + merged to `main` (platform `72f00da`+, drone `c935c5d`+, WL `6f2b83a`+):
> 7c product cutovers (drone `ca55_stack` + WL `ros2_ws`/`simulation`/`uXRCE_DDS_Agent`/`yolov8n_drpai`
> **deleted**); flat `ros/` **removed**; the codex scaling-review "doors-now" set — schema v2, bringup
> neutralization, and **#1 capability msg-vocab split** (active_track_msgs/gesture_msgs → rzv2h_perception_2d_msgs
> / rzv2h_human_pose_msgs / rzv2h_hri_msgs + drone_gesture_msgs), board-gated on .141/.140. The canonical
> board build is now `tools/cross_build_ros.sh` (aarch64 + arch gate); `build.sh --component ros` is native
> (CI/dry-run only). Deferred: agent core/plugin split (#4), `rt_firmware_iface` (#5), `src/platform` rename,
> `freertos_posix` de-dup — all gated on a concrete arm/hand spec. The sections below are the historical
> runbook; treat phase/ownership tables as superseded where they conflict with this banner.

Single owner of the CA55 (Linux "Brain") application stack — ROS2 nodes, CustomXRCEAgent, DRP-AI
runtime + model pipeline — consolidated into `rzv2h-platform`, namespaced `app/common` (shared) vs
`app/products/<p>` (product), selected by per-product bringup metapackages, driven by `products/<p>.yaml`.

## Done + verified (committed)

| Phase | What | Commit | Verified |
|-------|------|--------|----------|
| 1 | scaffold, products/*.yaml, tools/build.sh, validators, skeleton bringups | cc48def | guards + bringups build |
| 1.5 | Option B: config at current product paths; no firmware/submodule normalization | f242f93, b0992d9 | resolved vs both repos |
| 2 | drone `active_track_bringup` detector-default fix | 55c5ab8 (drone) | board launch |
| 3 | shared ROS → `app/common/ros` (additive) | d7278d6, 3312133 | Docker closure |
| 4 | extract `rzv2h_follow_core` (pure C++ + gtest) | 9af6780, d37e3d1 | ctest 100% |
| 5 | drone product nodes → `app/products/drone`; bringup self-contained | 2dc6cdf | 15-pkg closure |
| 6a | sense pkgs + `rzv2h_shm` package | cf917e6 | ctest 100% |
| 6b/6c | `wl_sil_node` cache-var refactor; `gesture_bringup` fold; CI topology | c06bd59 | equivalent-build (WL Gazebo = board) |
| 7a | shared `build_agent_core.sh` + `tools/build.sh --component agent` | 07c110c | agent cross-build (all guards) + **live-drone board gate** |
| 7b | systemd common template + `render_systemd.py` (dry-run) + taxonomy | ab0e911 | render functional-equiv |
| 8a-i | shared `rzv2h_drpai_runtime` de-dup (agent+detector+harness) | ea61118 | **live-drone: inference active, canonical libs** |
| 8b | DRP-AI model lock/fetch (`tools/drpai`, `model.lock.yaml`, .gitignore) | 7cb4bdd, 8084891 | validate-lock authoritative |

**Full test (HEAD):** schema+resolved (both products), boundary/duplicate/SHM-drift guards, model-lock
validate, build.sh fail-fast, common closure (13 pkgs), drone bringup closure (15 pkgs) — all green.

## Deferred to the coordinated hardware cutover (codex-confirmed sequencing)

Do in this order, as ONE flag-day per product where possible:

1. **7c — product thin wrappers.** In each product repo: convert `build_platform_agent.sh` → thin
   `tools/build_app.sh` that sources Poky + `exec`s `platform/.../tools/build.sh --product <p> --component agent
   --product-root <repo>`, then does the product's existing board deploy (kept product-side). Bump the
   `src/rzv2h-platform` submodule pin to this branch's SHA; switch `ros_base_paths` to `app/...`; delete the
   product's local ROS copies. Update the drone deploy script's config path:
   `share/active_track_bringup/config/active_track.yaml` → `share/rzv2h_bringup_drone/config/active_track.yaml`.
2. **7d — product CI lanes.** Real `tools/build.sh --product <p> --component {ros,agent,model} --product-root <repo>`
   + `check-product-yaml.py --mode resolved` in each product repo's CI.
3. **flat-`ros/` cleanup.** After BOTH products switch: `COLCON_IGNORE` then remove the platform's legacy
   flat `ros/`. Also retire drone `ca55_stack/third_party_bin/README.md` → point at `fetch_model.py`,
   quarantine WL root YOLO files, remove WL root `compile_model.sh`/`cut_onnx_model.py`.
4. **8a-ii — diverged-YOLO merge.** Reconcile `yolo_detector`/`camera_capture`/`image_streamer` (agent
   pose/hand/GStreamer/obstacle superset vs detector object-only) into `app/common/ai/rzv2h_yolo_runtime`,
   **gated by golden-output tests across pose+object modes**. + fold the agent's `rzv2h_shm` producer copy
   to consume the `rzv2h_shm` package (closes the SHM dual-copy; drift guard covers it until then).
5. **Phase 9 — renames.** `active_track_*`→`rzv2h_detect/track/select`, `gesture_*`→`rzv2h_*_sense`, etc.,
   per `package-ownership.md`. MESSAGE packages have NO compat shim (DDS type names are package-qualified) and
   ~343 product-repo files reference `active_track_msgs` — do this AFTER 7c, as one coordinated rename across
   platform + both products + a full board re-test.

Board gates each step (`board-smoke-test`, `ros2-bringup`, `drpai-build`, `hardware-safety` props-off).

## Open operational note
The live drone (192.168.0.141) currently runs the 8a-i **dev** agent binary (built off this uncommitted
branch). Released-agent backup: `/usr/bin/CustomXRCEAgent.8a-i-prev`
(`systemctl stop custom_xrce_agent; cp -a /usr/bin/CustomXRCEAgent.8a-i-prev /usr/bin/CustomXRCEAgent; systemctl start custom_xrce_agent`).
The proper agent install happens at 7c.

## Boundaries (locked)
`app/common/**` shared-only (guarded); `app/products/<p>/**` may use product-exclusive deps only when
declared in `products/<p>.yaml`. Firmware-tree + submodule-path normalization is a SEPARATE later effort
(Option B). Track B (CR8 bridge/runtime + freertos-port consumption) is codex-gated, off the CA55 path.
