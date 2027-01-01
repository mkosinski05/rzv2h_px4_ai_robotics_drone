/*
 * Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file yolo_detector.cpp
 * @brief YOLOv8n DRP-AI inference implementation using V2H Runtime
 *
 * Cut model with 6 raw Conv outputs (Detect head removed).
 * CPU postprocessing: DFL decode + sigmoid + anchor-free bbox decode + NMS.
 *
 * NEON FP16 optimization (Session 7):
 *   - Class scan uses float16x8_t (8 anchors per NEON instruction)
 *   - No FP16→FP32 conversion during scan (only for passing anchors)
 *   - Eliminates ~672K unnecessary conversions per frame
 */
#include "yolo_detector.h"
#include "drpai_helpers.h"
#include <builtin_fp16.h>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <cstring>
#include <sys/time.h>

#if defined(__ARM_FEATURE_FP16_VECTOR_ARITHMETIC)
#include <arm_neon.h>
#define USE_NEON_FP16 1
#else
#define USE_NEON_FP16 0
#endif

static float float16_to_float32(uint16_t a)
{
    return __extendXfYf2__<uint16_t, uint16_t, 10, float, uint32_t, 23>(a);
}

namespace AI {

/* ── Static constants ──────────────────────────────────────────────── */

constexpr int YoloDetector::STRIDES[NUM_SCALES];
constexpr int YoloDetector::GRID_SIZES[NUM_SCALES];

/* ── Helpers ────────────────────────────────────────────────────────── */

static double now_ms()
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000.0 + ts.tv_nsec / 1e6;
}

static float iou(const BBox& a, const BBox& b)
{
    const float ix1 = std::max(a.x1, b.x1);
    const float iy1 = std::max(a.y1, b.y1);
    const float ix2 = std::min(a.x2, b.x2);
    const float iy2 = std::min(a.y2, b.y2);
    const float iw  = std::max(0.0f, ix2 - ix1);
    const float ih  = std::max(0.0f, iy2 - iy1);
    const float inter = iw * ih;
    const float area_a = (a.x2 - a.x1) * (a.y2 - a.y1);
    const float area_b = (b.x2 - b.x1) * (b.y2 - b.y1);
    return inter / (area_a + area_b - inter + 1e-6f);
}

struct RawOutput {
    InOutDataType type;
    void*   ptr;
    int64_t count;
    int     channels;
    int     grid_size;
};

struct OutputLayout {
    int cat_idx[3];
    int kpt_idx[3];
    int bbox_idx[3];
    int cls_idx[3];
    int class_channels[3];
    bool pose;
    bool detect;
};

static OutputLayout identify_output_layout(std::vector<RawOutput>& raw)
{
    constexpr int grids[] = {80, 40, 20};
    constexpr int num_scales = sizeof(grids) / sizeof(grids[0]);
    OutputLayout layout{};
    std::vector<bool> fixed_output(raw.size(), false);
    for (int s = 0; s < num_scales; ++s) {
        layout.cat_idx[s] = -1;
        layout.kpt_idx[s] = -1;
        layout.bbox_idx[s] = -1;
        layout.cls_idx[s] = -1;
    }

    int cat_count = 0, kpt_count = 0, bbox_count = 0, cls_count = 0;
    for (size_t i = 0; i < raw.size(); ++i) {
        for (int s = 0; s < num_scales; ++s) {
            const int gs = grids[s];
            const int64_t grid_area = static_cast<int64_t>(gs) * gs;
            const int64_t count = raw[i].count;
            int* index = nullptr;

            if (count == 65 * grid_area) {
                raw[i].channels = 65;
                index = &layout.cat_idx[s];
                ++cat_count;
            } else if (count == 51 * grid_area) {
                raw[i].channels = 51;
                index = &layout.kpt_idx[s];
                ++kpt_count;
            } else if (count == 64 * grid_area) {
                raw[i].channels = 64;
                index = &layout.bbox_idx[s];
                ++bbox_count;
            }

            if (index) {
                fixed_output[i] = true;
                if (*index == -1) {
                    *index = static_cast<int>(i);
                    raw[i].grid_size = gs;
                }
                break;
            }
        }
    }

    bool found_class_layout = false;
    bool ambiguous_class_layout = false;
    for (int channels = 1; channels <= 80; ++channels) {
        int candidate_idx[num_scales] = {-1, -1, -1};
        bool duplicate = false;
        for (size_t i = 0; i < raw.size(); ++i) {
            if (fixed_output[i]) continue;
            for (int s = 0; s < num_scales; ++s) {
                const int64_t grid_area =
                    static_cast<int64_t>(grids[s]) * grids[s];
                if (raw[i].count != channels * grid_area) continue;
                if (candidate_idx[s] != -1) {
                    duplicate = true;
                } else {
                    candidate_idx[s] = static_cast<int>(i);
                }
                break;
            }
        }

        if (duplicate || candidate_idx[0] < 0 ||
            candidate_idx[1] < 0 || candidate_idx[2] < 0) {
            continue;
        }

        if (found_class_layout) {
            ambiguous_class_layout = true;
            continue;
        }
        found_class_layout = true;
        for (int s = 0; s < num_scales; ++s) {
            layout.cls_idx[s] = candidate_idx[s];
            layout.class_channels[s] = channels;
            raw[static_cast<size_t>(candidate_idx[s])].channels = channels;
            raw[static_cast<size_t>(candidate_idx[s])].grid_size = grids[s];
        }
        cls_count = 3;
    }

    const auto complete = [](const int (&indices)[3]) {
        return indices[0] >= 0 && indices[1] >= 0 && indices[2] >= 0;
    };
    const bool have_cat = cat_count == 3 && complete(layout.cat_idx);
    const bool have_kpt = kpt_count == 3 && complete(layout.kpt_idx);
    const bool have_bbox = bbox_count == 3 && complete(layout.bbox_idx);
    const bool have_cls = cls_count == 3;
    const bool one_class =
        layout.class_channels[0] == 1 &&
        layout.class_channels[1] == 1 &&
        layout.class_channels[2] == 1;
    const bool consistent_classes =
        layout.class_channels[0] > 0 &&
        layout.class_channels[0] == layout.class_channels[1] &&
        layout.class_channels[0] == layout.class_channels[2];

    layout.pose =
        (raw.size() == 6 && have_cat && have_kpt) ||
        (raw.size() == 9 && have_bbox && have_cls && have_kpt && one_class);
    layout.detect = raw.size() == 6 && have_bbox && have_cls &&
                    consistent_classes;
    if (ambiguous_class_layout) {
        layout.pose = false;
        layout.detect = false;
    }
    return layout;
}

/* ── Constructor / Destructor ──────────────────────────────────────── */

YoloDetector::YoloDetector()
    : input_size_(640)
    , num_anchors_(8400)  // 80*80 + 40*40 + 20*20
    , is_fully_decoded_(false)
    , conf_thresh_(0.15f)
    , nms_iou_thresh_(0.45f)
    , last_inference_ms_(0.0f)
{
}

YoloDetector::~YoloDetector()
{
}

uint64_t YoloDetector::GetLastDrpaiAddress()
{
    return runtime_.GetLastAddress();
}

/* ── Init ──────────────────────────────────────────────────────────── */

bool YoloDetector::Init(const std::string& model_dir)
{
    std::cout << "[YoloDetector] Initialising DRP-AI Runtime..." << std::endl;

    // Get DRP-AI memory start address via ioctl (required on V2H)
    uint64_t drpai_start_addr = 0;
    {
        int fd = open(DRPAI_DEV, O_RDWR);
        if (fd < 0) {
            std::cerr << "[ERROR] Failed to open " << DRPAI_DEV << ": " << strerror(errno) << std::endl;
            return false;
        }
        drpai_data_t drpai_area;
        if (ioctl(fd, DRPAI_GET_DRPAI_AREA, &drpai_area) != 0) {
            std::cerr << "[ERROR] DRPAI_GET_DRPAI_AREA failed: " << strerror(errno) << std::endl;
            close(fd);
            return false;
        }
        close(fd);
        drpai_start_addr = drpai_area.address;
        std::cout << "[YoloDetector] DRP-AI memory start: 0x" << std::hex << drpai_start_addr << std::dec << std::endl;
    }

    // Load PreRuntime FIRST (claims END of DRP-AI memory)
    std::string pre_dir = model_dir + "/preprocess";
    std::cout << "[YoloDetector] Loading PreRuntime from: " << pre_dir << std::endl;
    uint8_t ret = preruntime_.Load(pre_dir);
    if (ret != PRE_SUCCESS) {
        std::cerr << "[ERROR] Failed to load PreRuntime from " << pre_dir << std::endl;
        return false;
    }
    // Load DRP-AI Model SECOND (occupies START of DRP-AI memory)
    if (!runtime_.LoadModel(model_dir, drpai_start_addr)) {
        std::cerr << "[ERROR] Failed to load model via MeraDrpRuntimeWrapper" << std::endl;
        return false;
    }
    // Detect the fully decoded layout specially; raw TVM layouts are identified
    // by their per-scale tensor sizes, independent of output order.
    int num_out = runtime_.GetNumOutput();
    std::cout << "[YoloDetector] Model loaded. Outputs: " << num_out << std::endl;

    is_fully_decoded_ = false;
    if (num_out == 1) {
        // Fully-decoded pose model: 1 output [56, 8400] = 470400 elements
        // DRP-AI handles DFL decode + sigmoid; CPU only needs NMS.
        auto [type0, ptr0, count0] = runtime_.GetOutput(0);
        if (count0 == 56LL * 8400) {
            is_fully_decoded_ = true;
            std::cout << "[YoloDetector] Fully-decoded pose model ([56,8400] output, CPU NMS only)" << std::endl;
        } else {
            std::cerr << "[WARN] 1 output but unexpected count=" << count0
                      << " (expected 470400 for [56,8400])" << std::endl;
            return false;
        }
    } else {
        if (num_out <= 0) {
            std::cerr << "[ERROR] Model has no output tensors" << std::endl;
            return false;
        }
        std::vector<RawOutput> raw(static_cast<size_t>(num_out));
        for (int i = 0; i < num_out; ++i) {
            auto [type, ptr, count] = runtime_.GetOutput(i);
            raw[static_cast<size_t>(i)] = {type, ptr, count, 0, 0};
        }
        const auto layout = identify_output_layout(raw);
        if (layout.pose) {
            std::cout << "[YoloDetector] Pose model detected from TVM output shapes"
                      << " (outputs=" << num_out
                      << ", separate_class=" << (layout.cat_idx[0] < 0 ? "yes" : "no")
                      << ", keypoints=17)" << std::endl;
        } else if (layout.detect) {
            std::cout << "[YoloDetector] Detect model detected from TVM output shapes"
                      << " (outputs=" << num_out
                      << ", classes=" << layout.class_channels[0] << ")" << std::endl;
        } else {
            std::cerr << "[ERROR] Unsupported TVM output layout:";
            for (const auto& output : raw) std::cerr << " " << output.count;
            std::cerr << std::endl;
            return false;
        }
    }

    std::cout << "[YoloDetector] Model and PreRuntime loaded successfully." << std::endl;
    return true;
}

/* ── RunOnYUYV ─────────────────────────────────────────────────────── */

std::vector<Detection> YoloDetector::RunOnYUYV(const uint8_t* yuyv_data, int src_w, int src_h)
{
    if (!yuyv_data) return {};

    double t0 = now_ms();

    // ── Hardware Preprocessing (DRP-AI) ─────────────────────────────────
    s_preproc_param_t pre_param;
    pre_param.pre_in_shape_w = src_w;
    pre_param.pre_in_shape_h = src_h;
    pre_param.pre_in_addr    = (uintptr_t)yuyv_data;

    void* output_ptr = nullptr;
    uint32_t out_size = 0;
    uint8_t ret = preruntime_.Pre(&pre_param, &output_ptr, &out_size);
    double t_after_pre = now_ms();

    const uint32_t expected_elements = input_size_ * input_size_ * 3;
    bool use_preruntime = (ret == PRE_SUCCESS && out_size == expected_elements);

    // ── Software fallback: stretch-resize BGR(src_w×src_h) → float32(640×640) ──
    // Used when PreRuntime compiled for wrong output size (e.g. 224×224 instead of 640×640).
    static thread_local std::vector<float> sw_input_buf;
    if (!use_preruntime) {
        if (ret != PRE_SUCCESS) {
            // PRE failed — input is raw YUYV; we can't easily resize without conversion.
            // Log only occasionally to avoid log spam.
            static int fail_cnt = 0;
            if (++fail_cnt <= 3 || fail_cnt % 500 == 0)
                fprintf(stderr, "[YoloDetector] PreRuntime::Pre failed (ret=%d), using SW resize\n", ret);
        } else {
            static int sz_warn = 0;
            if (++sz_warn <= 1)
                fprintf(stderr, "[YoloDetector] PreRuntime size mismatch (%u vs %u): switching to SW resize\n",
                        out_size, expected_elements);
        }
        // Input buffer (yuyv_data) is actually BGR888 (GrabFrame converts to BGR).
        // Stretch-resize nearest-neighbor from src_w×src_h to input_size×input_size.
        // Output format: NCHW [3, dst, dst] normalized to [0,1] (YOLOv8 standard).
        sw_input_buf.resize(expected_elements);
        const uint8_t* bgr = yuyv_data;
        const int dst = input_size_;
        const int plane = dst * dst;
        float* ch_r = sw_input_buf.data();           // R plane [dst*dst]
        float* ch_g = sw_input_buf.data() + plane;   // G plane
        float* ch_b = sw_input_buf.data() + 2*plane; // B plane
        for (int dy = 0; dy < dst; ++dy) {
            int sy = dy * src_h / dst;
            const uint8_t* src_row = bgr + sy * src_w * 3;
            for (int dx = 0; dx < dst; ++dx) {
                int sx = dx * src_w / dst;
                const uint8_t* px = src_row + sx * 3;  // px[0]=B, px[1]=G, px[2]=R
                int pidx = dy * dst + dx;
                ch_r[pidx] = px[2] / 255.0f;
                ch_g[pidx] = px[1] / 255.0f;
                ch_b[pidx] = px[0] / 255.0f;
            }
        }
        t_after_pre = now_ms();
        output_ptr = sw_input_buf.data();
    }

    // ── Set Input and Run Inference ─────────────────────────────────────
    double t_before_setinput = now_ms();
    runtime_.SetInput(0, (float*)output_ptr);
    double t_before_run = now_ms();
    runtime_.Run();
    double t_after_run = now_ms();

    last_inference_ms_ = static_cast<float>(t_after_run - t0);

    static int timing_cnt = 0;
    ++timing_cnt;

    // ── Postprocess 6 outputs ───────────────────────────────────────────
    double t_before_post = now_ms();
    auto dets = PostprocessMultiOutput();
    double t_after_post = now_ms();

    if (timing_cnt <= 10 || timing_cnt % 100 == 0) {
        fprintf(stderr, "[PERF] Pre=%.1fms SetInput=%.1fms Run=%.1fms Post=%.1fms Total=%.1fms\n",
                t_after_pre        - t0,
                t_before_run       - t_before_setinput,
                t_after_run        - t_before_run,
                t_after_post       - t_before_post,
                t_after_post       - t0);
    }

    return dets;
}

/* ── DFL Decode (single anchor) ─────────────────────────────────── */

void YoloDetector::DflDecode(const float* bbox_feat, int n_anchors, float* ltrb_out)
{
    // Decode DFL for a SINGLE anchor.
    // bbox_feat points to start of bbox features for this scale: [64, n_anchors]
    // n_anchors = anchor index (overloaded: used as stride between channels)
    // ltrb_out receives 4 decoded distance values
    //
    // Layout: feat[(d*16+b) * stride + anchor_idx]
    // But here we call with bbox_feat already offset to the right anchor.

    // NOTE: This function is now called per-anchor with:
    //   bbox_feat = scale_bbox_data (full [64, H*W] array)
    //   n_anchors = H*W (stride between channels)
    //   ltrb_out  = 4-element output for this anchor
    // The anchor index is baked into bbox_feat offset.
    // Actually, let's keep it flexible with an anchor index parameter.
    // Caller should pass anchor_idx via ltrb_out context.

    // This overload is no longer used. See DflDecodeOne below.
    (void)bbox_feat;
    (void)n_anchors;
    (void)ltrb_out;
}

/** Decode DFL for a single anchor at index 'a' from bbox features [64, n_total]. */
static void DflDecodeOne(const float* bbox_feat, int n_total, int a, float ltrb[4])
{
    for (int d = 0; d < 4; ++d) {
        float vals[16];
        float max_val = -1e9f;
        for (int b = 0; b < 16; ++b) {
            vals[b] = bbox_feat[(d * 16 + b) * n_total + a];
            if (vals[b] > max_val) max_val = vals[b];
        }

        float sum_exp = 0.0f;
        for (int b = 0; b < 16; ++b) {
            vals[b] = expf(vals[b] - max_val);
            sum_exp += vals[b];
        }

        float dist = 0.0f;
        float inv_sum = 1.0f / sum_exp;
        for (int b = 0; b < 16; ++b) {
            dist += (vals[b] * inv_sum) * (float)b;
        }
        ltrb[d] = dist;
    }
}

/* ── Postprocess Multi-Output ──────────────────────────────────────── */

std::vector<Detection> YoloDetector::PostprocessMultiOutput()
{
    // ── Fully-decoded model: 1 output [56, 8400] ────────────────────────
    // DRP-AI has already applied DFL decode, anchor decode, and sigmoid.
    // Output channels: [cx, cy, w, h, conf, kpt[0..16][x,y,vis]]
    // All values in model coordinate space (640×640). CPU only needs NMS.
    if (is_fully_decoded_) {
        auto [type, ptr, count] = runtime_.GetOutput(0);
        constexpr int N_ANCHORS = 8400;
        constexpr int N_CH      = 56;   // 4 bbox + 1 conf + 17*3 kpt
        if (count != (int64_t)N_CH * N_ANCHORS) {
            fprintf(stderr, "[ERROR] Fully-decoded: expected %d elements, got %lld\n",
                    N_CH * N_ANCHORS, (long long)count);
            return {};
        }

        auto get = [&](int ch, int a) -> float {
            int idx = ch * N_ANCHORS + a;
            if (type == InOutDataType::FLOAT16)
                return float16_to_float32(((const uint16_t*)ptr)[idx]);
            return ((const float*)ptr)[idx];
        };

        std::vector<Detection> dets;
        dets.reserve(128);

        for (int a = 0; a < N_ANCHORS; ++a) {
            float conf = get(4, a);  // already sigmoid-applied by DRP-AI
            if (conf < conf_thresh_) continue;

            float cx = get(0, a), cy = get(1, a);
            float w  = get(2, a), h  = get(3, a);

            Detection det{};
            det.bbox.x1    = cx - w * 0.5f;
            det.bbox.y1    = cy - h * 0.5f;
            det.bbox.x2    = cx + w * 0.5f;
            det.bbox.y2    = cy + h * 0.5f;
            det.confidence = conf;
            det.class_id   = 0;  // person only

            for (int k = 0; k < 17; ++k) {
                det.kps[k][0] = get(5 + k * 3 + 0, a);
                det.kps[k][1] = get(5 + k * 3 + 1, a);
                det.kps[k][2] = get(5 + k * 3 + 2, a);  // sigmoid-applied
            }
            dets.push_back(det);
        }

        NMS(dets, nms_iou_thresh_);
        return dets;
    }

    /*
     * Raw TVM output layouts:
     *
     *   Detect mode (YOLOv8n, nc=80):
     *     bbox (64-ch): cv2.x [1,64,H,W] per scale
     *     cls  (1-80-ch): cv3.x [1,nc,H,W] per scale
     *
     *   Pose mode (combined heads):
     *     cat  (65-ch): cv2+cv3 concat [1,65,H,W] per scale  (64 bbox DFL + 1 cls)
     *     kpts (51-ch): cv4   [1,51,H,W] per scale           (17 kpts × 3: x,y,vis)
     *
     *   Pose mode (separate heads, current MERA2 artifact):
     *     bbox (64-ch), cls (1-ch), kpts (51-ch), each emitted at 3 scales.
     * Tensor identity comes from element count, not output ordering.
     */
    const int num_out = runtime_.GetNumOutput();
    if (num_out <= 0) return {};
    std::vector<RawOutput> raw(static_cast<size_t>(num_out));
    for (int i = 0; i < num_out; ++i) {
        auto [type, ptr, count] = runtime_.GetOutput(i);
        raw[static_cast<size_t>(i)] = {type, ptr, count, 0, 0};
    }
    const auto layout = identify_output_layout(raw);
    const bool have_pose = layout.pose;
    const bool have_detect = layout.detect;
    if (!have_pose && !have_detect) {
        static unsigned layout_errors = 0;
        if (++layout_errors <= 3 || layout_errors % 500 == 0) {
            fprintf(stderr, "[ERROR] Unrecognised TVM output layout (%zu tensors):",
                    raw.size());
            for (const auto& output : raw)
                fprintf(stderr, " %lld", static_cast<long long>(output.count));
            fprintf(stderr, "\n");
        }
        return {};
    }

    // Raw logit threshold: sigmoid(x) > t ⟺ x > log(t / (1-t))
    const float raw_thresh = logf(conf_thresh_ / (1.0f - conf_thresh_));

    std::vector<Detection> all_dets;
    all_dets.reserve(128);

    // ── DETECT MODE (YOLOv8n) ───────────────────────────────────────────
    if (have_detect && !have_pose) {
        static thread_local std::vector<float> max_scores;
        static thread_local std::vector<int>   max_classes;
        static thread_local std::vector<float> ch_buf;

        for (int s = 0; s < NUM_SCALES; ++s) {
            const int gs       = GRID_SIZES[s];
            const int stride   = STRIDES[s];
            const int n_anchor = gs * gs;
            const auto& braw = raw[layout.bbox_idx[s]];
            const auto& craw = raw[layout.cls_idx[s]];
            const uint16_t* cls_fp16 = (craw.type == InOutDataType::FLOAT16)
                                       ? (const uint16_t*)craw.ptr : nullptr;
            const float*    cls_fp32 = cls_fp16 ? nullptr : (const float*)craw.ptr;
            const uint16_t* bbox_fp16 = (braw.type == InOutDataType::FLOAT16)
                                        ? (const uint16_t*)braw.ptr : nullptr;
            const float*    bbox_fp32 = bbox_fp16 ? nullptr : (const float*)braw.ptr;

            max_scores.assign(n_anchor, -1e9f);
            max_classes.assign(n_anchor, 0);
            ch_buf.resize(n_anchor);

            for (int c = 0; c < craw.channels; ++c) {
                const float* row;
                if (cls_fp16) {
                    const uint16_t* src = cls_fp16 + c * n_anchor;
                    for (int a = 0; a < n_anchor; ++a)
                        ch_buf[a] = float16_to_float32(src[a]);
                    row = ch_buf.data();
                } else {
                    row = cls_fp32 + c * n_anchor;
                }
                for (int a = 0; a < n_anchor; ++a) {
                    if (row[a] > max_scores[a]) { max_scores[a] = row[a]; max_classes[a] = c; }
                }
            }

            for (int ay = 0; ay < gs; ++ay) {
                for (int ax = 0; ax < gs; ++ax) {
                    const int a = ay * gs + ax;
                    if (max_scores[a] < raw_thresh) continue;
                    float best_score = 1.0f / (1.0f + expf(-max_scores[a]));
                    float ltrb[4];
                    for (int d = 0; d < 4; ++d) {
                        float vals[16]; float mv = -1e9f;
                        for (int b = 0; b < 16; ++b) {
                            int idx = (d * 16 + b) * n_anchor + a;
                            float v = bbox_fp16 ? float16_to_float32(bbox_fp16[idx]) : bbox_fp32[idx];
                            vals[b] = v; if (v > mv) mv = v;
                        }
                        float se = 0.0f;
                        for (int b = 0; b < 16; ++b) { vals[b] = expf(vals[b] - mv); se += vals[b]; }
                        float dist = 0.0f, inv = 1.0f / se;
                        for (int b = 0; b < 16; ++b) dist += vals[b] * inv * (float)b;
                        ltrb[d] = dist;
                    }
                    float cx = (ax + 0.5f) * stride, cy = (ay + 0.5f) * stride;
                    Detection det{};
                    det.bbox.x1 = cx - ltrb[0] * stride; det.bbox.y1 = cy - ltrb[1] * stride;
                    det.bbox.x2 = cx + ltrb[2] * stride; det.bbox.y2 = cy + ltrb[3] * stride;
                    det.confidence = best_score; det.class_id = max_classes[a];
                    all_dets.push_back(det);
                }
            }
        }
    }
    // ── POSE MODE (YOLOv8-pose, 17 keypoints) ───────────────────────────
    else {
        for (int s = 0; s < NUM_SCALES; ++s) {
            const int gs       = GRID_SIZES[s];
            const int stride   = STRIDES[s];
            const int n_anchor = gs * gs;

            const bool combined_box_class = layout.cat_idx[s] >= 0;
            const auto& braw = raw[combined_box_class
                                   ? layout.cat_idx[s] : layout.bbox_idx[s]];
            const auto& craw = raw[combined_box_class
                                   ? layout.cat_idx[s] : layout.cls_idx[s]];
            const auto& kraw = raw[layout.kpt_idx[s]];

            const uint16_t* bbox_fp16 = (braw.type == InOutDataType::FLOAT16)
                                        ? (const uint16_t*)braw.ptr : nullptr;
            const float*    bbox_fp32 = bbox_fp16 ? nullptr : (const float*)braw.ptr;
            const uint16_t* cls_fp16 = (craw.type == InOutDataType::FLOAT16)
                                       ? (const uint16_t*)craw.ptr : nullptr;
            const float*    cls_fp32 = cls_fp16 ? nullptr : (const float*)craw.ptr;

            const uint16_t* kpt_fp16 = (kraw.type == InOutDataType::FLOAT16)
                                       ? (const uint16_t*)kraw.ptr : nullptr;
            const float*    kpt_fp32 = kpt_fp16 ? nullptr : (const float*)kraw.ptr;

            // Combined outputs keep cls at channel 64; separate outputs use channel 0.
            const int cls_channel = combined_box_class ? 64 : 0;
            for (int ay = 0; ay < gs; ++ay) {
                for (int ax = 0; ax < gs; ++ax) {
                    const int a = ay * gs + ax;

                    const int cls_idx = cls_channel * n_anchor + a;
                    float raw_cls = cls_fp16 ? float16_to_float32(cls_fp16[cls_idx])
                                             : cls_fp32[cls_idx];
                    if (raw_cls < raw_thresh) continue;
                    float conf = 1.0f / (1.0f + expf(-raw_cls));

                    // DFL decode bbox (channels 0-63)
                    float ltrb[4];
                    for (int d = 0; d < 4; ++d) {
                        float vals[16]; float mv = -1e9f;
                        for (int b = 0; b < 16; ++b) {
                            int idx = (d * 16 + b) * n_anchor + a;
                            float v = bbox_fp16 ? float16_to_float32(bbox_fp16[idx])
                                                : bbox_fp32[idx];
                            vals[b] = v; if (v > mv) mv = v;
                        }
                        float se = 0.0f;
                        for (int b = 0; b < 16; ++b) { vals[b] = expf(vals[b] - mv); se += vals[b]; }
                        float dist = 0.0f, inv = 1.0f / se;
                        for (int b = 0; b < 16; ++b) dist += vals[b] * inv * (float)b;
                        ltrb[d] = dist;
                    }
                    float cx = (ax + 0.5f) * stride, cy = (ay + 0.5f) * stride;

                    Detection det{};
                    det.bbox.x1 = cx - ltrb[0] * stride; det.bbox.y1 = cy - ltrb[1] * stride;
                    det.bbox.x2 = cx + ltrb[2] * stride; det.bbox.y2 = cy + ltrb[3] * stride;
                    det.confidence = conf;
                    det.class_id   = 0;  // person

                    // Decode 17 keypoints from kpt tensor [51, H, W]
                    // Layout: kpt[k*3+j, ay, ax]  (CHW: ch-first)
                    // Matches Ultralytics kpts_decode for ndim==3:
                    //   x_pixel = (raw_x * 2.0 + anchor_x - 0.5) * stride
                    //   y_pixel = (raw_y * 2.0 + anchor_y - 0.5) * stride
                    //   vis = sigmoid(raw_vis)
                    // No sigmoid on raw_x/y — they are direct regression offsets.
                    for (int k = 0; k < 17; ++k) {
                        auto kget = [&](int ch) -> float {
                            int idx = ch * n_anchor + a;
                            return kpt_fp16 ? float16_to_float32(kpt_fp16[idx]) : kpt_fp32[idx];
                        };
                        float rx = kget(k * 3 + 0);
                        float ry = kget(k * 3 + 1);
                        float rv = kget(k * 3 + 2);
                        det.kps[k][0] = (rx * 2.0f + ax - 0.5f) * stride;
                        det.kps[k][1] = (ry * 2.0f + ay - 0.5f) * stride;
                        det.kps[k][2] = 1.0f / (1.0f + expf(-rv));
                    }
                    all_dets.push_back(det);
                }
            }
        }
    }

    NMS(all_dets, nms_iou_thresh_);
    return all_dets;
}

/* ── NMS ───────────────────────────────────────────────────────────── */

void YoloDetector::NMS(std::vector<Detection>& dets, float iou_thresh)
{
    std::sort(dets.begin(), dets.end(),
              [](const Detection& a, const Detection& b) {
                  return a.confidence > b.confidence;
              });

    std::vector<bool> suppressed(dets.size(), false);
    std::vector<Detection> result;
    result.reserve(dets.size());

    for (size_t i = 0; i < dets.size(); ++i) {
        if (suppressed[i]) continue;
        result.push_back(dets[i]);

        for (size_t j = i + 1; j < dets.size(); ++j) {
            if (suppressed[j]) continue;
            if (dets[i].class_id != dets[j].class_id) continue;
            if (iou(dets[i].bbox, dets[j].bbox) > iou_thresh)
                suppressed[j] = true;
        }
    }
    dets = std::move(result);
}

} // namespace AI
