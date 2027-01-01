/*
 * Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "yolox_hand_detector.h"
#include <builtin_fp16.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>

namespace AI {

static float yx_f16_to_f32(uint16_t a)
{
    return __extendXfYf2__<uint16_t, uint16_t, 10, float, uint32_t, 23>(a);
}

static double yx_now_ms()
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000.0 + ts.tv_nsec / 1e6;
}

static float yx_iou(const HandBox& a, const HandBox& b)
{
    const float ix1 = std::max(a.x1, b.x1), iy1 = std::max(a.y1, b.y1);
    const float ix2 = std::min(a.x2, b.x2), iy2 = std::min(a.y2, b.y2);
    const float iw = std::max(0.0f, ix2 - ix1), ih = std::max(0.0f, iy2 - iy1);
    const float inter = iw * ih;
    const float ua = (a.x2 - a.x1) * (a.y2 - a.y1) + (b.x2 - b.x1) * (b.y2 - b.y1) - inter;
    return ua > 0.0f ? inter / ua : 0.0f;
}

YoloxHandDetector::YoloxHandDetector() {}
YoloxHandDetector::~YoloxHandDetector() {}

uint64_t YoloxHandDetector::GetLastDrpaiAddress() { return runtime_.GetLastAddress(); }

bool YoloxHandDetector::Init(const std::string& model_dir, uint64_t start_addr)
{
    fprintf(stderr, "[YoloxHand] Init from %s (start_addr=0x%llx)\n",
            model_dir.c_str(), (unsigned long long)start_addr);

    const std::string pre_dir = model_dir + "/preprocess";
    // CRITICAL: give this 2nd PreRuntime an EXPLICIT DRP-AI address. With the default
    // (INVALID_ADDR) every PreRuntime claims the END of the 512 MB DRP-AI region, so the yolox
    // PreRuntime and the pose PreRuntime overlap — loading yolox silently corrupts the pose
    // preprocess and pose then outputs zero detections (PERSON view goes blank). The models
    // themselves chain bottom-up (~112 MB total: pose 0x240M, yolox 0x244M, landmark 0x247M),
    // and the pose PreRuntime sits at the top, so 0x250M (mid-region) is free for ours.
    // HAND_YOLOX_PRE_ADDR overrides if the layout ever changes.
    uint64_t pre_addr = 0x250000000ULL;
    if (const char* e = getenv("HAND_YOLOX_PRE_ADDR")) { uint64_t v = strtoull(e, nullptr, 0); if (v) pre_addr = v; }
    const uint8_t ret = preruntime_.Load(pre_dir, pre_addr);
    use_preruntime_ = (ret == PRE_SUCCESS);
    if (!use_preruntime_)
        fprintf(stderr, "[YoloxHand] PreRuntime load FAILED (ret=%u) — CPU preprocess fallback needed\n", ret);
    else
        fprintf(stderr, "[YoloxHand] PreRuntime loaded OK (2nd PreRuntime coexists with pose)\n");

    if (!runtime_.LoadModel(model_dir, start_addr)) {
        fprintf(stderr, "[YoloxHand] LoadModel FAILED\n");
        return false;
    }

    num_out_ = runtime_.GetNumOutput();
    if (num_out_ >= 1) {
        auto [t0, p0, c0] = runtime_.GetOutput(0);
        (void)t0; (void)p0;
        out0_count_ = (long long)c0;
    }
    // Parse the VALUE, not just presence: the board's /etc/default file ships
    // HAND_YOLOX_DEBUG=0, so a presence-only test left the per-frame channel-max
    // log spamming the journal in production. Off unless set to 1/true/yes/on.
    debug_ = false;
    if (const char* e = getenv("HAND_YOLOX_DEBUG")) {
        debug_ = (e[0] == '1' || e[0] == 't' || e[0] == 'T' || e[0] == 'y' || e[0] == 'Y' || e[0] == 'o' || e[0] == 'O');
    }
    { const char* c = getenv("HAND_YOLOX_CONF"); if (c && *c) { float f = (float)atof(c); if (f>0.f && f<1.f) conf_thresh_ = f; } }
    fprintf(stderr, "[YoloxHand] conf=%.3f debug=%d\n", conf_thresh_, (int)debug_);
    fprintf(stderr, "[YoloxHand] Model loaded: outputs=%d out0_count=%lld (channel-major [1,6,H,W] per scale) debug=%d\n",
            num_out_, out0_count_, (int)debug_);

    ready_ = true;
    return true;
}

std::vector<HandBox> YoloxHandDetector::RunOnYUYV(const uint8_t* bgr, int src_w, int src_h)
{
    if (!ready_ || !bgr) return {};
    const double t0 = yx_now_ms();

    const bool dbg = debug_ && ((dbg_n_++ % 30) == 0);

    void* output_ptr = nullptr;
    uint32_t out_size = 0;
    const uint32_t expected = (uint32_t)input_size_ * input_size_ * 3;
    bool ran_pre = false;
    uint8_t pre_ret = 255;
    if (use_preruntime_) {
        s_preproc_param_t pre{};
        pre.pre_in_shape_w = src_w;
        pre.pre_in_shape_h = src_h;
        pre.pre_in_addr    = (uintptr_t)bgr;
        pre_ret = preruntime_.Pre(&pre, &output_ptr, &out_size);
        if (pre_ret == PRE_SUCCESS && out_size == expected) ran_pre = true;
        if (!ran_pre) {
            fprintf(stderr, "[YoloxHand] PreRuntime rejected camera frame "
                            "(ret=%u, output=%u, expected=%u); disabling it and using CPU preprocess\n",
                    pre_ret, out_size, expected);
            use_preruntime_ = false;
        }
    }
    // CPU preprocess fallback — only used if the DRP PreRuntime fails to run (it shouldn't: the
    // preprocess is regenerated for the 640×480 BGR camera, see project_option_c_yolox_hand). Mirrors
    // the DRP op chain so the model still sees a sane input: nearest-resize STRETCH src → input_size²,
    // BGR→RGB, raw 0..255, NCHW float32 (ADD=0/MUL=1, matching the preprocess weight.bin).
    static thread_local std::vector<float> cpu_in;
    if (!ran_pre) {
        cpu_in.resize((size_t)expected);
        const int dst = input_size_, plane = dst * dst;
        float* cr = cpu_in.data();            // ch0 = R
        float* cg = cpu_in.data() + plane;    // ch1 = G
        float* cb = cpu_in.data() + 2 * plane; // ch2 = B
        for (int dy = 0; dy < dst; ++dy) {
            const int syy = dy * src_h / dst;
            for (int dx = 0; dx < dst; ++dx) {
                const int sxx = dx * src_w / dst;
                const uint8_t* px = bgr + ((size_t)syy * src_w + sxx) * 3;  // px[0]=B px[1]=G px[2]=R
                const int o = dy * dst + dx;
                cr[o] = px[2]; cg[o] = px[1]; cb[o] = px[0];
            }
        }
        output_ptr = cpu_in.data();
    }
    if (dbg)
        fprintf(stderr, "[YoloxHand] Pre ran=%d ret=%u src=%dx%d cpu_pp=%d\n",
                (int)ran_pre, pre_ret, src_w, src_h, (int)!ran_pre);

    runtime_.SetInput(0, (float*)output_ptr);
    runtime_.Run();
    last_ms_ = (float)(yx_now_ms() - t0);

    // Decode all per-scale outputs (channel-major [1,6,H,W]) into 640-space boxes, then NMS,
    // then map 640 → camera (PreRuntime stretch-resized src → 640).
    std::vector<HandBox> boxes;
    for (int i = 0; i < num_out_; ++i) {
        auto [type, ptr, count] = runtime_.GetOutput(i);
        DecodeScale(type, ptr, (long long)count, boxes);
    }
    NMS(boxes, nms_iou_);

    // Diagnostic (HAND_YOLOX_DEBUG): dump scale-0 value ranges + the best anchor's raw 6-tuple so
    // we can tell whether obj/cls are pre-sigmoided ([0,1]) or raw logits, and whether the layout
    // (channel-major) is right — when no box appears with a hand in frame.
    if (dbg) {
        for (int s = 0; s < num_out_; ++s) {
            auto [ts, ps, cs] = runtime_.GetOutput(s);
            const long long hw = (long long)cs / 6;
            if (hw <= 0) continue;
            const bool f16 = (ts == InOutDataType::FLOAT16);
            const uint16_t* q16 = f16 ? (const uint16_t*)ps : nullptr;
            const float*    q32 = f16 ? nullptr : (const float*)ps;
            auto v = [&](int ch, long long i) {
                const long long o = (long long)ch * hw + i;
                return f16 ? yx_f16_to_f32(q16[o]) : q32[o];
            };
            float mx[6] = {-1e30f,-1e30f,-1e30f,-1e30f,-1e30f,-1e30f};
            float mn[6] = {1e30f,1e30f,1e30f,1e30f,1e30f,1e30f};
            float s_oc = -1e30f, s_cl = -1e30f;  // max obj*cls, max cls-alone
            for (long long i = 0; i < hw; ++i) {
                for (int ch = 0; ch < 6; ++ch) { const float x = v(ch,i); if (x>mx[ch]) mx[ch]=x; if (x<mn[ch]) mn[ch]=x; }
                const float oc = v(4,i)*v(5,i); if (oc>s_oc) s_oc=oc;
                if (v(5,i)>s_cl) s_cl=v(5,i);
            }
            fprintf(stderr, "[YoloxHand] s%d g=%lld ch-max[%.2f %.2f %.2f %.2f %.3f %.3f] "
                    "ch4-range[%.3f,%.3f] ch5-range[%.3f,%.3f] obj*cls=%.3f cls=%.3f boxes=%zu\n",
                    s, hw, mx[0],mx[1],mx[2],mx[3],mx[4],mx[5], mn[4],mx[4], mn[5],mx[5],
                    s_oc, s_cl, boxes.size());
        }
    }

    // Map decoded 640-space boxes → camera pixels (DRP + CPU fallback both stretch src → 640).
    const float sx = (float)src_w / (float)input_size_;
    const float sy = (float)src_h / (float)input_size_;
    for (auto& b : boxes) { b.x1 *= sx; b.x2 *= sx; b.y1 *= sy; b.y2 *= sy; }
    return boxes;
}

void YoloxHandDetector::DecodeScale(InOutDataType type, const void* ptr, long long count,
                                    std::vector<HandBox>& out)
{
    // count = 6 * H * W (channels x,y,w,h,obj,cls). Square grid → stride = 640/grid.
    const long long hw = count / 6;
    if (hw <= 0) return;
    const int grid = (int)std::lround(std::sqrt((double)hw));
    if ((long long)grid * grid != hw) return;            // not a square scale → skip
    const float stride = (float)input_size_ / (float)grid;

    const bool is_f16 = (type == InOutDataType::FLOAT16);
    const uint16_t* p16 = is_f16 ? (const uint16_t*)ptr : nullptr;
    const float*    p32 = is_f16 ? nullptr : (const float*)ptr;
    auto val = [&](int ch, long long idx) -> float {
        const long long o = (long long)ch * hw + idx;
        return is_f16 ? yx_f16_to_f32(p16[o]) : p32[o];
    };

    for (int row = 0; row < grid; ++row) {
        for (int col = 0; col < grid; ++col) {
            const long long idx = (long long)row * grid + col;
            const float obj = val(4, idx);
            const float cls = val(5, idx);
            const float score = obj * cls;   // model bakes the sigmoid (ref: app_yolox_cam)
            if (!(score >= conf_thresh_)) continue;       // NaN-safe
            const float cx = (val(0, idx) + (float)col) * stride;
            const float cy = (val(1, idx) + (float)row) * stride;
            const float w  = std::exp(val(2, idx)) * stride;
            const float h  = std::exp(val(3, idx)) * stride;
            if (!std::isfinite(cx) || !std::isfinite(cy) || !std::isfinite(w) || !std::isfinite(h))
                continue;
            HandBox b;
            b.x1 = cx - w * 0.5f; b.y1 = cy - h * 0.5f;
            b.x2 = cx + w * 0.5f; b.y2 = cy + h * 0.5f;
            b.score = score;
            out.push_back(b);
        }
    }
}

void YoloxHandDetector::NMS(std::vector<HandBox>& boxes, float iou_thresh)
{
    std::sort(boxes.begin(), boxes.end(),
              [](const HandBox& a, const HandBox& b) { return a.score > b.score; });
    std::vector<HandBox> keep;
    for (const auto& b : boxes) {
        bool drop = false;
        for (const auto& k : keep) {
            // Standard IoU suppression PLUS containment: a big hand fires on two scales (s1+s2)
            // with nested boxes whose IoU stays under the threshold (small-inside-large), leaving a
            // duplicate box on one hand. Also drop b when it mostly overlaps a higher-score box
            // relative to the SMALLER area (intersection / min-area), which catches the nesting.
            const float ix1 = std::max(b.x1, k.x1), iy1 = std::max(b.y1, k.y1);
            const float ix2 = std::min(b.x2, k.x2), iy2 = std::min(b.y2, k.y2);
            const float iw = std::max(0.0f, ix2 - ix1), ih = std::max(0.0f, iy2 - iy1);
            const float inter = iw * ih;
            const float ab = std::max(0.0f, (b.x2 - b.x1) * (b.y2 - b.y1));
            const float ak = std::max(0.0f, (k.x2 - k.x1) * (k.y2 - k.y1));
            const float min_area = std::min(ab, ak);
            const float contain = min_area > 0.0f ? inter / min_area : 0.0f;
            if (yx_iou(b, k) > iou_thresh || contain > 0.6f) { drop = true; break; }
        }
        if (!drop) keep.push_back(b);
    }
    boxes.swap(keep);
}

} // namespace AI
