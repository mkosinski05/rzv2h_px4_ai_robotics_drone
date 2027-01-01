# #1 — Capability-based message-vocabulary split (the IRREVERSIBLE flag-day)

Codex scaling review, High finding: the message/topic ABI freezes drone/WL vocabulary. DDS type names
are package-qualified with **no compat shim**, so once a 3rd product (6-DOF arm / dexterous hand) pins the
platform, these names are a **one-way door**. This plan reshapes Phase 9 from a mechanical
`active_track_* → rzv2h_*` rename into a **capability split**, and — most importantly — separates
**gesture OBSERVATION** (what body pose was seen, neutral for any robot) from **robot ACTION intent**
(LAND / RTL / HOVER — drone-only).

Status: schema v2 (#3, `5fcb3d7`) + bringup neutralization (#2 core, `3745f6c`) are DONE and reversible.
This file is the design for the remaining irreversible part. **Not yet executed — review the map first.**

## Rename / split map

| Current package · type | New package · type | Capability / owner |
|---|---|---|
| `active_track_msgs/Detection` | `rzv2h_perception_2d_msgs/Detection2D` | perception_2d (common capability) |
| `active_track_msgs/DetectionArray` | `rzv2h_perception_2d_msgs/Detection2DArray` | perception_2d |
| `active_track_msgs/TrackedObject` | `rzv2h_perception_2d_msgs/Track2D` | perception_2d |
| `active_track_msgs/TrackedObjectArray` | `rzv2h_perception_2d_msgs/Track2DArray` | perception_2d |
| `gesture_msgs/PoseKeypoint(s)`, `PoseKeypointsArray`, `HandKeypoints` | `rzv2h_human_pose_msgs/*` | perception (human pose; neutral observation) |
| `gesture_msgs/GestureCommand` | **SPLIT** → `rzv2h_hri_msgs/GestureObservation` | human_gesture (OBSERVATION only) |
| `gesture_msgs/GestureControllerState` | `<drone>/…/DroneGestureControllerState` | **drone product** (follow-controller telemetry) |
| `rzv2h_chassis_msgs/CmdBody` | keep (already platform-named) or `rzv2h_mobile_base_msgs/CmdBody` | mobile_base |
| *(new, empty scaffold)* | `rzv2h_manipulation_msgs/{JointGoal,GraspPose,Wrench,TactileArray}` | manipulation (arm/hand) |

## The critical split: observation ≠ action

`GestureCommand` today carries drone-flavored enums (`GESTURE_LAND` = arms crossed, `GESTURE_RTL` =
hands on head, `GESTURE_ORBIT_*`). The enum *names* bake a drone action into a "common" message.

- **`rzv2h_hri_msgs/GestureObservation`** (NEW, neutral) — describes the BODY POSE observed, by pose, not
  by action: `POSE_NONE, T_POSE, RIGHT_ARM_UP, RIGHT_ARM_DOWN, LEFT_ARM_OUT, RIGHT_ARM_OUT,
  BOTH_ARMS_FORWARD, BOTH_ARMS_BACK, OPEN_PALM_HELD, FIST_HELD, ARMS_CROSSED, HANDS_ON_HEAD,
  FOREARM_UP, FOREARM_DOWN, FOREARM_ACROSS, FOREARM_OUT` + `track_id, confidence, hold_frames`. Any robot
  that watches humans can consume this.
- **Drone action mapping** stays in the drone `gesture_controller` (product): it maps
  `ARMS_CROSSED → LAND`, `HANDS_ON_HEAD → RTL`, `FOREARM_* → ORBIT_*`, etc. — already param-driven
  ("controller maps these to flight actions via params"), so the binding moves cleanly to the product.
- A dexterous-hand product would define its OWN observation→action mapping (e.g. `OPEN_PALM → release`)
  without inheriting `LAND`/`RTL`.

## Migration sequence (ADDITIVE → board-gate → remove old; mirrors the 7c cutovers)

1. Create the NEW msg packages alongside the old (no consumer change yet). Build both.
2. Migrate platform-internal consumers (detector/tracker/selector, gesture_bridge/classifier,
   follow_core, the agent's SHM type names) to the new types. `gesture_classifier` emits
   `GestureObservation` (pose enums); the drone action mapping moves to `gesture_controller`.
3. Migrate BOTH products' nodes (drone gesture_controller/px4_follower/qgc_track_bridge; WL
   wl_follower/wl_sil). Move `GestureControllerState` to the drone product.
4. **Board gate BOTH products** — DDS type hashes change, so ROS nodes + agent rebuild + redeploy;
   re-provision .141 (drone) + .140 (WL); verify topics + the gesture→action behavior end-to-end.
5. Remove the old msg packages. Update `docs/interfaces.md` topic/type table + the boundary guard.

## Codex REQUEST-CHANGES — FINAL decisions (locked) + status

Codex approved the capability architecture, changed the vocabulary. Final, locked:
1. **perception_2d** — `Detection2D/Detection2DArray/Track2D/Track2DArray` (drop `Detection/TrackedObject`)
   + move srv → `SetTrack2DSelection`. ✓ created.
2. **human_pose + hri SPLIT** — `rzv2h_human_pose_msgs/{Keypoint2D,HumanPose2D,HumanPose2DArray,
   HandKeypoints2D}` with `keypoint_format` (COCO_17/MEDIAPIPE_*); `rzv2h_hri_msgs/GestureObservation`
   = neutral OBS_* enum + `OBS_CUSTOM` + `label` + `vocabulary` + `body_part` (finger-gesture escape hatch).
   ✓ created.
3. **granularity** — keep all 3 packages separate (pose=perception observation; hri=semantic event;
   neither folds into perception_2d). ✓.
4. **CmdBody** — KEEP `rzv2h_chassis_msgs/CmdBody` (CR8 OpenAMP ABI; rename = churn, no benefit). ✓ untouched.
5. **manipulation** — do NOT scaffold `JointGoal/GraspPose/Wrench/TactileArray` (riskiest one-way door, no
   spec); use `geometry_msgs/WrenchStamped` when needed. ✓ not created.
6. **latent doors** — `GestureControllerState` + `SetGestureMode` → DRONE PRODUCT pkg (not common/hri);
   classifier params action-names (`land/rtl/orbit/climb`) → observation-names; topic decision
   (`/perception/*`+`/hri/*` vs document `/active_track/*` as legacy). Guards: do NOT touch CmdBody/CR8;
   do NOT change `rzv2h_shm` binary layout (rebuild/redeploy agent only if a shared struct truly changes).

## Status
- **Phase 1b DONE** (`cd774a2`, branch feat/capability-msg-split): the 3 new packages created additively +
  cross-build green. No consumer migrated yet — fully reversible to here.
- **Remaining (the bulk):** 1c migrate platform consumers (detector/tracker/selector → perception_2d;
  gesture_bridge → human_pose; gesture_classifier in→human_pose / out→hri GestureObservation + rename its
  action-params to observation-params; check follow_core/twist). 1d move GestureControllerState+SetGestureMode
  to a drone product msg pkg + migrate both products (drone gesture_controller/px4_follower/qgc_track_bridge;
  WL wl_follower/wl_sil) + the observation→action mapping into gesture_controller. 1e topic-name decision +
  board-gate BOTH (.141/.140: rebuild+redeploy ROS+agent, verify DDS types + SHM + CR8 CmdBody path) +
  remove old msg packages + bump product pins + update docs/interfaces.md + boundary guard.

## Topic decision (1e)
Topics are NOT renamed in this pass — the package-qualified TYPE names are the one-way door, not topic
strings. `/perception/poses` + `/perception/gestures` already use the capability namespace; `/active_track/*`
(tracks, set_target) stays as a LEGACY-but-active topic namespace (renaming topics is extra churn + board
risk for no ABI benefit). The platform ABI is the message *types* (rzv2h_perception_2d_msgs / human_pose /
hri / drone_gesture_msgs); `/active_track/*` topic names are documented legacy, candidates for a later,
separate topic-rename pass if desired.
