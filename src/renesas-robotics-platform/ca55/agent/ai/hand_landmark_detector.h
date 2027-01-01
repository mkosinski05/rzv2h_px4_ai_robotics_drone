/*
 * Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file hand_landmark_detector.h
 * @brief Hand 21-keypoint detector (MediaPipe-style) using DRP-AI Runtime
 *
 * Triggered by YOLOv8s-pose wrist keypoints (kps[9]=left, kps[10]=right).
 * Input: BGR camera frame + wrist position → crop → 256×256 CPU resize → DRP-AI.
 * Output: 21 hand landmarks [x, y, z] in [0,1] crop-normalized coordinates.
 * Supports direct [1,21,3] landmarks and [1,21,H,W] heatmap outputs.
 *
 * MediaPipe hand keypoints (0-based):
 *   0=WRIST, 1-4=THUMB, 5-8=INDEX, 9-12=MIDDLE, 13-16=RING, 17-20=PINKY
 */
#ifndef AI_HAND_LANDMARK_DETECTOR_H
#define AI_HAND_LANDMARK_DETECTOR_H

#include "MeraDrpRuntimeWrapper.h"
#include <vector>
#include <string>
#include <cstdint>

namespace AI {

struct HandLm {
    float x, y, z;   // x, y in [0,1] within the crop; z = depth (arbitrary units)
};

struct HandDetection {
    HandLm lm[21];
    int  crop_x, crop_y, crop_size;  // crop region in camera frame (pixels)
    float rot_rad;  // CCW rotation (radians) to apply when drawing: corrects model canonical→actual arm direction
    bool valid;
};

class HandLandmarkDetector {
public:
    HandLandmarkDetector();
    ~HandLandmarkDetector() = default;

    HandLandmarkDetector(const HandLandmarkDetector&) = delete;
    HandLandmarkDetector& operator=(const HandLandmarkDetector&) = delete;

    /**
     * Load the DRP-AI hand landmark model.
     * @param model_dir   directory with deploy.so / deploy.json / deploy.params
     * @param start_addr  DRP-AI CMA address (must be AFTER the YOLO model's footprint)
     * @return true on success
     */
    bool Init(const std::string& model_dir, uint64_t start_addr);

    bool IsReady() const { return ready_; }

    /**
     * Run hand landmark inference on a wrist crop from the camera frame.
     * @param bgr_cam     BGR888 camera frame (cam_w × cam_h)
     * @param cam_w       camera frame width
     * @param cam_h       camera frame height
     * @param wrist_x     wrist x in camera pixels
     * @param wrist_y     wrist y in camera pixels
     * @param elbow_x     elbow x in camera pixels (used for crop size estimate)
     * @param elbow_y     elbow y in camera pixels
     * @param elbow_vis   true if elbow keypoint is visible (use elbow for crop scale)
     */
    HandDetection Run(const uint8_t* bgr_cam, int cam_w, int cam_h,
                      float wrist_x, float wrist_y,
                      float elbow_x, float elbow_y, bool elbow_vis);

    // Option C: run from a YOLOX hand bounding box (camera px) instead of the pose wrist.
    // Crops on the box centre (square, longer side, upright) and reuses the same gate as Run().
    HandDetection RunFromBox(const uint8_t* bgr_cam, int cam_w, int cam_h,
                             float bx1, float by1, float bx2, float by2);

    float GetLastInferenceMs() const { return last_ms_; }

private:
    static constexpr int INPUT_SIZE = 256;  // model input: 256×256

    MeraDrpRuntimeWrapper runtime_;
    std::vector<float>    input_buf_;  // [3, 256, 256] NCHW float32 RGB
    bool                  ready_     = false;
    float                 last_ms_   = 0.0f;
    int                   lm_out_idx_ = -1;   // direct landmarks or 21-channel heatmaps
    bool                  lm_heatmap_ = false;
    int                   lm_heatmap_side_ = 0;
    int                   pr_out_idx_ = -1;   // output index for presence score (optional)

    // ── Temporal-hysteresis presence gate ──────────────────────────────────────────────────
    // When the model has a presence output, ACQUIRE needs `acquire_frames_` consecutive frames
    // >= presence_acquire_; once acquired, MAINTAIN until `drop_frames_` consecutive frames fall
    // below presence_floor_. Models without a presence tensor rely on the hand-box/wrist detector.
    // Defaults are tunable via env (parsed in Init) so thresholds can be swept on-board w/o rebuild.
    float                 presence_floor_   = 0.12f;  // HAND_PRESENCE_FLOOR  : maintain floor
    float                 presence_acquire_ = 0.25f;  // HAND_PRESENCE_ACQUIRE: start-tracking gate
    int                   acquire_frames_   = 2;      // HAND_ACQUIRE_FRAMES  : consecutive to acquire
    int                   drop_frames_      = 8;      // HAND_DROP_FRAMES     : consecutive to drop
                                                       //   (8 ≈ 0.3-0.8s hold; keeps the lock through
                                                       //   brief edge-on presence dips so the box
                                                       //   does not flicker out when the hand rotates)
    bool                  lm_debug_         = false;  // HAND_LM_DEBUG=1      : per-frame presence log
    int                   presence_streak_  = 0;      // consecutive ≥acquire frames (while !acquired)
    int                   drop_streak_      = 0;      // consecutive <floor frames (while acquired)
    bool                  acquired_         = false;  // currently tracking a hand
    float                 stale_reset_ms_   = 400.0f; // HAND_STALE_RESET_MS  : gap that hard-resets state
    double                last_run_ms_      = 0.0;    // monotonic ms of the previous Run() call

    // ── Two-pass landmark refine ────────────────────────────────────────────────────────────
    // Pass 1 localizes from the pose-wrist crop; pass 2 re-crops on the bounding-box centre of
    // landmarks 1..20 (palm+fingers, excluding the wrist), sized by hand span and oriented by the
    // wrist→middle-MCP axis, and is adopted only if its presence >= pass 1's. Fixes the wrist-low /
    // box-too-small symptoms of the forearm-sized, wrist-centred crop, with no cross-frame state.
    bool                  refine_enabled_   = true;   // HAND_REFINE=0 disables the second pass
    float                 refine_margin_    = 1.8f;   // HAND_REFINE_MARGIN  : crop = hand_span × this

    // Age the gate by one "miss" (a frame that produced no usable hand: bad input, unparseable
    // output, or non-finite presence). Mirrors a below-floor frame so a gap of misses — or
    // early-return frames — can never leave `acquired_` stuck. Drops after drop_frames_ misses.
    void NoteMiss();

    // Crop at (cx,cy,crop_sz,rot), run one inference, decode + un-rotate the 21 landmarks into
    // camera-aligned crop-normalized coords, and read the presence score. Returns false on bad
    // frame dims, out-of-frame centre, unparseable output, or any non-finite / out-of-range
    // (|x|,|y| > 8) landmark. presence is left NaN (not 1.0) when a presence output is expected but
    // its read fails, so the caller fails closed instead of treating it as a confident hand.
    bool InferCrop(const uint8_t* bgr, int cam_w, int cam_h,
                   int cx, int cy, int crop_sz, float rot_rad,
                   HandLm out_lm[21], float& presence);

    // Shared crop → infer → 2-pass refine → hysteresis gate (callers pick the crop + do the
    // staleness reset / input finite-gates first). elbow_vis is for the debug log only.
    HandDetection RunCropGated(const uint8_t* bgr_cam, int cam_w, int cam_h,
                               int cx1, int cy1, int crop_sz, float rot_rad, bool elbow_vis);

    // Rotate-crop the BGR frame centred on (cx,cy), bilinear-resize to
    // INPUT_SIZE×INPUT_SIZE with a CCW rot_rad pre-rotation so the hand always
    // appears upright to the model, convert BGR→RGB, normalize /255 → NCHW float32.
    void CropResizeNorm(const uint8_t* bgr, int bw, int bh,
                        int cx, int cy, int crop_sz, float rot_rad);
};

} // namespace AI

#endif // AI_HAND_LANDMARK_DETECTOR_H
