# Model & Artifact Versioning — rzv2h-platform

> **Rule:** Model binary, labels, camera config, and preprocessing parameters must
> always be versioned together as a unit. Never deploy a new model without updating
> all related artifacts.

> **⚠️ IMPLEMENTED FLOW (Phase 8b — canonical, supersedes the `model.yaml` design below).**
> The pipeline shipped in code is **`model.lock.yaml`**-based, not `model.yaml`:
> - Per-version lock `models/<name>/vX.Y.Z/model.lock.yaml` with `target`, `runtime`,
>   `configs`, and `artifacts: [{file, uri, sha256}]` (per-artifact **sha256**, not a single
>   `artifact_hash`). `preprocess.json`/`postprocess.json`/`README.md` are committed; binaries under
>   `artifacts/<target>/` are git-ignored.
> - **`tools/drpai/fetch_model.py validate-lock --offline`** is the authoritative CI gate (schema +
>   target/runtime + non-zero sha; rejects all-zero stubs). `fetch` downloads by `uri`, verifies sha256,
>   then runs **`tools/drpai/patch_base_addr.py`** (note the `tools/drpai/` path, not `tools/`).
> - Products reference a lock via `products/<p>.yaml` `model_locks.<role>`; `tools/build.sh --component
>   model` validates the declared locks.
>
> The `model.yaml` / single `artifact_hash` / `tools/patch_base_addr.py` descriptions in §3 and the
> checklists below are the **older design** and are retained only as background until this doc is
> rewritten to the lock-based flow.

---

## 1. Artifact Set (must be versioned together)

Each model release consists of the following files — missing any one file = incomplete release:

### YOLOv8 Pose (primary model)

```
models/yolov8s_pose/
  vX.Y.Z/
    drpai_yolov8s_pose_output/    ← DRP-AI Translator output (.bin artifacts, patched)
      *.bin
      *.json
    labels.txt                    ← COCO class names (80 classes)
    preprocess.json               ← Input normalization parameters
    postprocess.json              ← Confidence threshold, NMS params, keypoint order
    camera_profile.yaml           ← fx, fy, cx, cy, width, height
    model.yaml                    ← Release metadata (see Section 3)
```

### YOLOv8n Detection (fallback / WL obstacle avoidance)

```
models/yolov8n_detect/
  vX.Y.Z/
    drpai_yolov8n_output/
    labels.txt
    preprocess.json
    postprocess.json
    camera_profile.yaml
    model.yaml
```

### Hand Landmark (drone only)

```
models/hand_landmark/
  vX.Y.Z/
    drpai_hand_landmark_output/
    postprocess.json              ← 21-keypoint order, handedness threshold
    model.yaml
```

---

## 2. Version Scheme

Format: `vMAJOR.MINOR.PATCH`

| Bump | When |
|------|------|
| MAJOR | Input/output shape change, keypoint order change, class list change — not backward compatible |
| MINOR | Retrain with new data, threshold tuning, accuracy improvement |
| PATCH | Base-address patch fix, minor metadata correction |

**MAJOR bump requires updating consumer code** (postprocess logic, bridge nodes).
MINOR and PATCH are drop-in replacements.

---

## 3. `model.yaml` — Mandatory Metadata

Every model release MUST include this file:

```yaml
# model.yaml
name: yolov8s_pose
version: v1.2.0
base_model: yolov8s-pose.pt         # upstream checkpoint
onnx_opset: 18
drpai_translator_version: 3.x.x
build_date: 2026-05-22

artifact_hash:
  drpai_output_dir: sha256:abc123...  # hash of entire output directory
  labels:          sha256:def456...
  preprocess:      sha256:789ghi...
  postprocess:     sha256:jkl012...

input:
  resolution: [640, 640]
  format: RGB
  normalization: [0.0, 1.0]          # [min, max] after normalize

output:
  num_classes: 80
  num_keypoints: 17                  # 0 if no keypoints
  keypoint_format: COCO_17           # or MEDIAPIPE_21, CUSTOM_N

performance:
  target_inference_ms: 30            # hard requirement: ≤30 ms
  measured_inference_ms: 22.4        # measured on actual board
  test_board: rz-cmn-v1
  test_date: 2026-05-20

compatibility:
  min_platform_version: v0.1.0       # minimum rzv2h-platform version
  drpai_base_address_patched: true   # 0x2400000000 → 0x00 patch applied
```

---

## 4. Base Address Patch (mandatory before deploy)

DRP-AI Translator always emits `0x2400000000` as the base address in output artifacts.
This MUST be patched to `0x00` before deployment:

```bash
# Apply patch:
python3 tools/patch_base_addr.py \
  --input drpai_output/ \
  --from 0x2400000000 \
  --to 0x00

# Verify patch applied correctly:
grep -r "2400000000" drpai_output/ && echo "PATCH FAILED" || echo "OK"
```

**An unpatched model release must not be pushed to the `models/` directory.**
CI must verify `artifact_hash` before accepting a model release.

---

## 5. Camera Profile

Each board hardware revision requires its own camera profile:

```yaml
# camera_profile.yaml
profile_name: rz-cmn-v1-imx219
board_revision: rz-cmn-v1
sensor: IMX219
resolution: [1640, 1232]        # capture resolution
inference_crop: [640, 640]      # center crop fed to DRP-AI
intrinsics:
  fx: 1842.3
  fy: 1842.3
  cx: 820.0
  cy: 616.0
distortion: [k1, k2, p1, p2, k3]   # Brown-Conrady coefficients
calibration_date: 2026-04-15
calibration_tool: ros2 camera_calibration
```

Wrong camera profile → incorrect pinhole distance estimation → follower cannot
maintain correct standoff distance.

---

## 6. Postprocess Config

```json
{
  "confidence_threshold": 0.45,
  "nms_iou_threshold": 0.45,
  "pose_confidence_threshold": 0.3,
  "keypoint_order": "COCO_17",
  "keypoints": [
    "nose", "left_eye", "right_eye", "left_ear", "right_ear",
    "left_shoulder", "right_shoulder", "left_elbow", "right_elbow",
    "left_wrist", "right_wrist", "left_hip", "right_hip",
    "left_knee", "right_knee", "left_ankle", "right_ankle"
  ],
  "anchor_format": "yolov8"
}
```

Changing `keypoint_order` is a MAJOR version bump.

---

## 7. Runtime Logging

The agent AI thread MUST log the following at startup:

```
[AI] Model: yolov8s_pose v1.2.0
[AI] Artifact hash: sha256:abc123...
[AI] Camera profile: rz-cmn-v1-imx219
[AI] Inference target: ≤30 ms
[AI] DRP-AI base address patched: YES
```

This log enables post-incident debugging of "which model version was the robot running."

---

## 8. Deploy Checklist

Before deploying a new model to the board:

```
[ ] model.yaml has all required fields
[ ] artifact_hash verified (sha256sum)
[ ] base address patch applied and verified
[ ] camera_profile.yaml matches the target board hardware
[ ] postprocess.json thresholds tested on recorded video
[ ] measured inference time ≤30 ms on actual board
[ ] model.yaml: drpai_base_address_patched: true
[ ] CI artifact hash check passed
```

---

## 9. Storage Policy

```
rzv2h-platform/
  models/
    yolov8s_pose/
      v1.2.0/
        model.yaml        ← commit this
        README.md         ← download link for binary artifacts
    yolov8n_detect/
    hand_landmark/
```

Binary artifacts (`.bin` files) are NOT committed to git directly.
Store in an internal artifact registry or git-lfs (if total size < 100 MB).
