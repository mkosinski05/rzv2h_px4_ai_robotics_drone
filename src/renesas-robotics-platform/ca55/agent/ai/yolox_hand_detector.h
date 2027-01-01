/*
 * Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file yolox_hand_detector.h
 * @brief YOLOX hand detector (direct hand-bbox ROI) on DRP-AI V2H, for the 3-model
 *        Option-C pipeline (pose + yolox_hand + hand_landmark).
 *
 * Unlike YoloDetector (the FIRST model, gets its DRP-AI base from ioctl), this is a
 * later model in the chain, so Init() takes the start_addr returned by the previous
 * model's GetLastDrpaiAddress() — same convention as HandLandmarkDetector.
 *
 * Output: single tensor [1, 8400, 6] fp16 = (cx,cy,w,h,obj,cls) per anchor over the
 * 3 YOLOX scales (80²+40²+20² = 8400), single class (hand). CPU decode = grid/stride
 * + sigmoid + NMS (see yolox_model.cpp reference, renesas-rdk/rzv_yolox).
 */
#ifndef AI_YOLOX_HAND_DETECTOR_H
#define AI_YOLOX_HAND_DETECTOR_H

#include "MeraDrpRuntimeWrapper.h"
#include "PreRuntime.h"
#include <vector>
#include <string>
#include <cstdint>

namespace AI {

struct HandBox {
    float x1, y1, x2, y2;   // camera-frame pixels
    float score;
};

class YoloxHandDetector {
public:
    YoloxHandDetector();
    ~YoloxHandDetector();
    YoloxHandDetector(const YoloxHandDetector&) = delete;
    YoloxHandDetector& operator=(const YoloxHandDetector&) = delete;

    // Later model in the DRP-AI chain → takes start_addr (NOT ioctl), like HandLandmarkDetector.
    // Loads its PreRuntime (preprocess/) + the model at start_addr.
    bool Init(const std::string& model_dir, uint64_t start_addr);
    bool IsReady() const { return ready_; }

    // BGR frame in (GrabFrame already converts YUYV→BGR). Returns hand boxes in camera pixels.
    // Run YOLOX hand-box inference and decode the three channel-major [1,6,H,W] output scales.
    std::vector<HandBox> RunOnYUYV(const uint8_t* bgr, int src_w, int src_h);

    // Runtime confidence override (QGC conf_min). 0 or out-of-range → keep current.
    void     SetConfThreshold(float c) { if (c > 0.0f && c < 1.0f) conf_thresh_ = c; }
    float    GetLastInferenceMs() const { return last_ms_; }
    int      GetInputSize() const { return input_size_; }
    uint64_t GetLastDrpaiAddress();

private:
    MeraDrpRuntimeWrapper runtime_;
    PreRuntime            preruntime_;
    int   input_size_   = 640;
    bool  ready_        = false;
    bool  use_preruntime_ = false;   // false → CPU-preprocess fallback (Mitigation B)
    float last_ms_      = 0.0f;
    float conf_thresh_  = 0.5f;
    float nms_iou_      = 0.45f;
    int   num_out_      = 0;
    long long out0_count_ = 0;
    bool  debug_        = false;   // HAND_YOLOX_DEBUG=1 → throttled per-scale channel-max log
    int   dbg_n_        = 0;

    // Decode one per-scale channel-major output [1,6,H,W] into 640-space boxes (appends to out).
    void DecodeScale(InOutDataType type, const void* ptr, long long count, std::vector<HandBox>& out);
    static void NMS(std::vector<HandBox>& boxes, float iou_thresh);
};

} // namespace AI

#endif // AI_YOLOX_HAND_DETECTOR_H
