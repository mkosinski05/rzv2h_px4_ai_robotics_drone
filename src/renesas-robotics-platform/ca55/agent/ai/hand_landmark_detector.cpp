/*
 * Copyright (c) 2025 Renesas Electronics Corporation and/or its affiliates
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "hand_landmark_detector.h"
#include "drpai_helpers.h"

#include <algorithm>
#include <cinttypes>
#include <cmath>
#include <limits>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sys/time.h>
#include <cstdint>

static inline float f16_to_f32(uint16_t h)
{
    uint32_t sign = (h >> 15) & 1u;
    uint32_t exp  = (h >> 10) & 0x1fu;
    uint32_t mant =  h        & 0x3ffu;
    uint32_t f;
    if (exp == 0) {
        if (mant == 0) { f = sign << 31; }
        else {
            exp = 1;
            while (!(mant & 0x400u)) { mant <<= 1; --exp; }
            mant &= 0x3ffu;
            f = (sign << 31) | ((exp + 112u) << 23) | (mant << 13);
        }
    } else if (exp == 31) {
        f = (sign << 31) | 0x7f800000u | (mant << 13);
    } else {
        f = (sign << 31) | ((exp + 112u) << 23) | (mant << 13);
    }
    float r; memcpy(&r, &f, 4); return r;
}

namespace AI {

static double hand_now_ms()
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000.0 + ts.tv_nsec / 1e6;
}

HandLandmarkDetector::HandLandmarkDetector()
{
    input_buf_.resize(INPUT_SIZE * INPUT_SIZE * 3, 0.0f);
}

// True only if `end` points at the terminator after skipping trailing whitespace — i.e. the whole
// env string was consumed by the number. Rejects trailing garbage like "0.25abc" / "4 x".
static bool fully_consumed(const char* end)
{
    while (*end == ' ' || *end == '\t' || *end == '\n' || *end == '\r' || *end == '\v' || *end == '\f')
        ++end;
    return *end == '\0';
}

// Parse a float env var into [lo,hi]; keep the passed-in default on missing/empty/garbage/trailing-
// junk/non-finite/out-of-range (strtof rejects NaN/Inf-only via end-pointer + isfinite + range).
static float env_float(const char* name, float def, float lo, float hi)
{
    const char* s = getenv(name);
    if (!s || !*s) return def;
    char* end = nullptr;
    float v = strtof(s, &end);
    if (end == s || !fully_consumed(end) || !std::isfinite(v) || v < lo || v > hi) return def;
    return v;
}

// Parse an int env var; keep default on missing/empty/garbage/trailing-junk or out of [lo,1e6].
static int env_int(const char* name, int def, int lo)
{
    const char* s = getenv(name);
    if (!s || !*s) return def;
    char* end = nullptr;
    long v = strtol(s, &end, 10);
    if (end == s || !fully_consumed(end) || v < lo || v > 1000000L) return def;
    return (int)v;
}

bool HandLandmarkDetector::Init(const std::string& model_dir, uint64_t start_addr)
{
    fprintf(stderr, "[HandLM] Loading DRP-AI hand landmark model from: %s\n",
            model_dir.c_str());
    fprintf(stderr, "[HandLM] DRP-AI start address: 0x%" PRIx64 "\n", start_addr);

    if (!runtime_.LoadModel(model_dir, start_addr)) {
        fprintf(stderr, "[HandLM] Failed to load model\n");
        return false;
    }

    int num_out = runtime_.GetNumOutput();
    if (num_out < 1) {
        fprintf(stderr, "[HandLM] Unexpected output count: %d\n", num_out);
        return false;
    }

    // Scan outputs for direct landmarks or a 21-channel square heatmap tensor.
    lm_out_idx_ = -1;
    pr_out_idx_ = -1;
    lm_heatmap_ = false;
    lm_heatmap_side_ = 0;
    for (int i = 0; i < num_out; ++i) {
        auto [dtype, ptr, count] = runtime_.GetOutput(i);
        (void)dtype;
        (void)ptr;
        fprintf(stderr, "[HandLM] Output[%d]: count=%lld\n", i, (long long)count);
        const long long area = count > 0 && count % 21 == 0 ? count / 21 : 0;
        const long long side = area > 0
                                   ? std::llround(std::sqrt(static_cast<double>(area))) : 0;
        const bool heatmap = side >= 2 && side <= INPUT_SIZE && side * side == area;
        if ((count == 63 || heatmap) && lm_out_idx_ < 0)
            lm_out_idx_ = i;
        else if (count == 1 && pr_out_idx_ < 0)
            pr_out_idx_ = i;
    }

    if (lm_out_idx_ < 0) {
        fprintf(stderr, "[HandLM] No landmark output found (need count>=63)\n");
        return false;
    }

    const auto [lm_dtype, lm_ptr, lm_count] = runtime_.GetOutput(lm_out_idx_);
    (void)lm_dtype;
    if (!lm_ptr) {
        fprintf(stderr, "[HandLM] Landmark output pointer is null\n");
        return false;
    }
    if (lm_count == 63) {
        lm_heatmap_ = false;
    } else if (lm_count % 21 == 0) {
        const long long area = lm_count / 21;
        const long long side = std::llround(std::sqrt(static_cast<double>(area)));
        if (side >= 2 && side <= INPUT_SIZE && side * side == area) {
            lm_heatmap_ = true;
            lm_heatmap_side_ = static_cast<int>(side);
        }
    }
    if (lm_count != 63 && !lm_heatmap_) {
        fprintf(stderr, "[HandLM] Unsupported landmark tensor size: %lld "
                        "(expected 63 values or 21 square heatmaps)\n",
                static_cast<long long>(lm_count));
        return false;
    }
    if (lm_heatmap_)
        fprintf(stderr, "[HandLM] Using %d x %d heatmaps for 21 landmarks\n",
                lm_heatmap_side_, lm_heatmap_side_);

    // Presence-gate thresholds (env-tunable; sweep on-board without rebuild).
    presence_floor_   = env_float("HAND_PRESENCE_FLOOR",   presence_floor_,   0.0f, 1.0f);
    presence_acquire_ = env_float("HAND_PRESENCE_ACQUIRE", presence_acquire_, 0.0f, 1.0f);
    if (presence_acquire_ < presence_floor_)   // acquire must be >= floor (else hysteresis inverts)
        presence_acquire_ = presence_floor_;
    acquire_frames_   = env_int("HAND_ACQUIRE_FRAMES", acquire_frames_, 1);
    drop_frames_      = env_int("HAND_DROP_FRAMES",    drop_frames_,    1);
    // Lower bound 150ms (> a couple of frame periods at ~10-30Hz): a smaller stale window would
    // hard-reset the gate on normal cadence (or every frame at 0) and the hand could never acquire.
    stale_reset_ms_   = env_float("HAND_STALE_RESET_MS", stale_reset_ms_, 150.0f, 100000.0f);
    refine_enabled_   = (env_int("HAND_REFINE", refine_enabled_ ? 1 : 0, 0) != 0);
    refine_margin_    = env_float("HAND_REFINE_MARGIN", refine_margin_, 1.0f, 4.0f);
    lm_debug_         = (env_int("HAND_LM_DEBUG", 0, 0) != 0);

    ready_ = true;
    fprintf(stderr, "[HandLM] Hand landmark model ready: lm=output[%d], presence=output[%d]\n",
            lm_out_idx_, pr_out_idx_);
    fprintf(stderr, "[HandLM] presence gate: floor=%.2f acquire=%.2f acquire_frames=%d "
                    "drop_frames=%d stale_reset_ms=%.0f debug=%d\n",
            presence_floor_, presence_acquire_, acquire_frames_, drop_frames_,
            stale_reset_ms_, (int)lm_debug_);
    fprintf(stderr, "[HandLM] refine: enabled=%d margin=%.2f\n",
            (int)refine_enabled_, refine_margin_);
    return true;
}

void HandLandmarkDetector::CropResizeNorm(const uint8_t* bgr, int bw, int bh,
                                           int cx, int cy, int crop_sz, float rot_rad)
{
    // Rotate-crop bilinear resize → INPUT_SIZE×INPUT_SIZE NCHW float32 RGB /255.
    // For each output pixel in canonical (upright) model space, un-rotate CCW by
    // rot_rad to find the source location in the camera frame and bilinear-sample.
    // This ensures the hand always appears upright to the model regardless of arm angle.
    const int dst = INPUT_SIZE;
    const int plane = dst * dst;
    float* ch_r = input_buf_.data();
    float* ch_g = input_buf_.data() + plane;
    float* ch_b = input_buf_.data() + 2 * plane;

    const float cos_r = cosf(rot_rad);
    const float sin_r = sinf(rot_rad);
    const float fcx   = (float)cx;
    const float fcy   = (float)cy;
    const float fcsz  = (float)crop_sz;

    for (int ody = 0; ody < dst; ++ody) {
        const float ny = (ody + 0.5f) / dst - 0.5f;  // canonical normalized [-0.5, 0.5]
        for (int odx = 0; odx < dst; ++odx) {
            const float nx = (odx + 0.5f) / dst - 0.5f;

            // Un-rotate canonical → camera-aligned (CCW by rot_rad)
            const float ox = cos_r * nx - sin_r * ny;
            const float oy = sin_r * nx + cos_r * ny;

            // Map to camera frame pixel coordinates (centre of crop = wrist)
            const float src_x = fcx + ox * fcsz;
            const float src_y = fcy + oy * fcsz;

            // Bilinear interpolation with clamp-to-edge
            const int   sx0 = std::max(0, std::min(bw - 1, (int)floorf(src_x)));
            const int   sx1 = std::max(0, std::min(bw - 1, sx0 + 1));
            const int   sy0 = std::max(0, std::min(bh - 1, (int)floorf(src_y)));
            const int   sy1 = std::max(0, std::min(bh - 1, sy0 + 1));
            const float wx  = src_x - floorf(src_x);
            const float wy  = src_y - floorf(src_y);

            const uint8_t* p00 = bgr + (sy0 * bw + sx0) * 3;
            const uint8_t* p01 = bgr + (sy0 * bw + sx1) * 3;
            const uint8_t* p10 = bgr + (sy1 * bw + sx0) * 3;
            const uint8_t* p11 = bgr + (sy1 * bw + sx1) * 3;

            for (int c = 0; c < 3; ++c) {
                float v = (1.0f - wy) * ((1.0f - wx) * p00[c] + wx * p01[c])
                         + wy         * ((1.0f - wx) * p10[c] + wx * p11[c]);
                float* ch = (c == 0) ? ch_b : (c == 1) ? ch_g : ch_r;
                ch[ody * dst + odx] = v / 255.0f;
            }
        }
    }
}

void HandLandmarkDetector::NoteMiss()
{
    // A frame that produced no usable hand. Age the gate exactly like a below-floor frame so that
    // scattered early-return paths (bad pose input, unparseable output, non-finite presence) cannot
    // leave the state stuck acquired across a gap.
    if (acquired_) {
        if (++drop_streak_ >= drop_frames_) {
            acquired_        = false;
            drop_streak_     = 0;
            presence_streak_ = 0;
        }
    } else {
        presence_streak_ = 0;  // break the consecutive-acquire run
    }
}

bool HandLandmarkDetector::InferCrop(const uint8_t* bgr, int cam_w, int cam_h,
                                     int cx, int cy, int crop_sz, float rot_rad,
                                     HandLm out_lm[21], float& presence)
{
    // Default presence: 1.0 only when the model truly has no presence output (old-branch parity).
    // When a presence output IS expected, start at NaN so a failed read fails closed downstream
    // instead of being treated as a confident hand.
    presence = (pr_out_idx_ < 0) ? 1.0f : std::numeric_limits<float>::quiet_NaN();
    if (cam_w <= 0 || cam_h <= 0) return false;                       // fail-closed on bad frame dims
    if (cx < 0 || cx >= cam_w || cy < 0 || cy >= cam_h) return false;

    // Rotate-crop → model input, then run DRP-AI inference.
    CropResizeNorm(bgr, cam_w, cam_h, cx, cy, crop_sz, rot_rad);
    runtime_.SetInput(0, input_buf_.data());
    runtime_.Run();

    // Landmark output is either [1,21,3] coordinates or [1,21,H,W] heatmaps.
    auto [dtype, ptr, count] = runtime_.GetOutput(lm_out_idx_);
    if (!ptr || count < 63) return false;

    if (lm_heatmap_) {
        const long long plane = static_cast<long long>(lm_heatmap_side_) * lm_heatmap_side_;
        const uint16_t* h16 = dtype == InOutDataType::FLOAT16
                                  ? static_cast<const uint16_t*>(ptr) : nullptr;
        const float* f32 = h16 ? nullptr : static_cast<const float*>(ptr);
        for (int i = 0; i < 21; ++i) {
            float peak = -std::numeric_limits<float>::infinity();
            long long peak_idx = -1;
            const long long begin = static_cast<long long>(i) * plane;
            for (long long p = 0; p < plane; ++p) {
                const float value = h16 ? f16_to_f32(h16[begin + p]) : f32[begin + p];
                if (std::isfinite(value) && value > peak) {
                    peak = value;
                    peak_idx = p;
                }
            }
            if (peak_idx < 0) return false;
            out_lm[i].x = static_cast<float>(peak_idx % lm_heatmap_side_) /
                          static_cast<float>(lm_heatmap_side_ - 1);
            out_lm[i].y = static_cast<float>(peak_idx / lm_heatmap_side_) /
                          static_cast<float>(lm_heatmap_side_ - 1);
            out_lm[i].z = 0.0f;
        }
    } else if (dtype == InOutDataType::FLOAT16) {
        const uint16_t* h16 = static_cast<const uint16_t*>(ptr);
        for (int i = 0; i < 21; ++i) {
            float x = f16_to_f32(h16[i * 3 + 0]);
            float y = f16_to_f32(h16[i * 3 + 1]);
            float z = f16_to_f32(h16[i * 3 + 2]);
            if (x > 1.5f) x /= static_cast<float>(INPUT_SIZE);  // pixel-range → normalize
            if (y > 1.5f) y /= static_cast<float>(INPUT_SIZE);
            out_lm[i].x = x; out_lm[i].y = y; out_lm[i].z = z;
        }
    } else {
        const float* f32 = static_cast<const float*>(ptr);
        float max_xy = 0.0f;
        for (int i = 0; i < 21; ++i) {
            max_xy = std::max(max_xy, f32[i * 3 + 0]);
            max_xy = std::max(max_xy, f32[i * 3 + 1]);
        }
        const float scale = (max_xy > 1.5f) ? (1.0f / INPUT_SIZE) : 1.0f;
        for (int i = 0; i < 21; ++i) {
            out_lm[i].x = f32[i * 3 + 0] * scale;
            out_lm[i].y = f32[i * 3 + 1] * scale;
            out_lm[i].z = f32[i * 3 + 2];
        }
    }

    // Un-rotate canonical → camera-aligned crop space so draw maps via crop_x + lm.x*crop_size.
    if (rot_rad != 0.0f) {
        const float cos_r = cosf(rot_rad);
        const float sin_r = sinf(rot_rad);
        for (int i = 0; i < 21; ++i) {
            float dx = out_lm[i].x - 0.5f;
            float dy = out_lm[i].y - 0.5f;
            out_lm[i].x = 0.5f + cos_r * dx - sin_r * dy;
            out_lm[i].y = 0.5f + sin_r * dx + cos_r * dy;
        }
    }

    // Finite + range gate: a non-finite OR finite-but-huge landmark must never produce a hand.
    // x/y are crop-normalized (~[0,1], a little past after un-rotate); bound well beyond that so the
    // camera-space (int) casts the caller derives from these (span/centre) can never overflow. z is
    // depth in arbitrary units → finite-only.
    for (int i = 0; i < 21; ++i) {
        if (!std::isfinite(out_lm[i].x) || !std::isfinite(out_lm[i].y) || !std::isfinite(out_lm[i].z))
            return false;
        if (out_lm[i].x < -8.0f || out_lm[i].x > 8.0f || out_lm[i].y < -8.0f || out_lm[i].y > 8.0f)
            return false;
    }

    if (pr_out_idx_ >= 0) {
        auto [pdt, pptr, pcnt] = runtime_.GetOutput(pr_out_idx_);
        if (pptr && pcnt >= 1)
            presence = (pdt == InOutDataType::FLOAT16)
                           ? f16_to_f32(static_cast<const uint16_t*>(pptr)[0])
                           : static_cast<const float*>(pptr)[0];
    }
    return true;
}

HandDetection HandLandmarkDetector::Run(const uint8_t* bgr_cam, int cam_w, int cam_h,
                                         float wrist_x, float wrist_y,
                                         float elbow_x, float elbow_y, bool elbow_vis)
{
    HandDetection result{};
    result.valid   = false;
    result.rot_rad = 0.0f;

    if (!ready_ || !bgr_cam) return result;

    // Wall-clock staleness reset: Run() is NOT called while there is no person/wrist (the worker
    // skips it), so the frame-counting gate cannot tick itself during such gaps. If too long has
    // elapsed since the previous call, hard-reset the gate so a re-appearing hand must re-pass the
    // acquire confirmation instead of resuming a stale `acquired_` state. CLOCK_MONOTONIC.
    const double now_ms = hand_now_ms();
    if (last_run_ms_ > 0.0 && (now_ms - last_run_ms_) > (double)stale_reset_ms_) {
        acquired_        = false;
        presence_streak_ = 0;
        drop_streak_     = 0;
    }
    last_run_ms_ = now_ms;

    // Fail-closed on non-finite / out-of-range pose inputs before any float→int cast (UB guard:
    // a YOLO keypoint can be NaN/Inf or finite-but-huge even at high visibility; (int)NaN and
    // (int)>INT_MAX are UB). Bound to a frame-relative range, far below INT_MAX.
    const float coord_lim = 8.0f * (float)((cam_w > cam_h) ? cam_w : cam_h);
    auto in_range = [coord_lim](float v) {
        return std::isfinite(v) && v > -coord_lim && v < coord_lim;
    };
    if (!in_range(wrist_x) || !in_range(wrist_y)) { NoteMiss(); return result; }
    if (elbow_vis && (!in_range(elbow_x) || !in_range(elbow_y))) { NoteMiss(); return result; }

    // Crop size: 2.5× wrist→elbow distance (clamped [80,220]), centred on the wrist, rotated to
    // bring the forearm upright (rot_rad = atan2(arm_dy,arm_dx)+π/2). This is the original,
    // accuracy-proven crop from the feature/ros2-gesture-control demo; the model expects the
    // wrist at the bottom with fingers pointing up.
    int   crop_sz;
    float rot_rad = 0.0f;
    if (elbow_vis) {
        float dx = wrist_x - elbow_x;
        float dy = wrist_y - elbow_y;
        float arm_len = sqrtf(dx * dx + dy * dy);
        crop_sz = (int)(arm_len * 2.5f);
        if (arm_len > 10.0f)
            rot_rad = atan2f(dy, dx) + float(M_PI) / 2.0f;
    } else {
        // Elbow not confidently seen (common when the arm is raised): the forearm can't size the
        // crop, so use a larger fixed fallback than the old 110 — a too-small crop captures only a
        // partial hand → low model presence → the hand gets rejected (poor detection rate).
        crop_sz = 150;
    }
    crop_sz = std::max(80, std::min(220, crop_sz));

    return RunCropGated(bgr_cam, cam_w, cam_h, (int)wrist_x, (int)wrist_y, crop_sz, rot_rad, elbow_vis);
}

// Option C: crop from a YOLOX hand bbox (camera px). Mirrors Run()'s staleness reset, then
// crops on the box centre (square, longer side, upright) and shares the gate via RunCropGated.
HandDetection HandLandmarkDetector::RunFromBox(const uint8_t* bgr_cam, int cam_w, int cam_h,
                                               float bx1, float by1, float bx2, float by2)
{
    HandDetection result{};
    result.valid   = false;
    result.rot_rad = 0.0f;
    if (!ready_ || !bgr_cam) return result;

    const double now_ms = hand_now_ms();
    if (last_run_ms_ > 0.0 && (now_ms - last_run_ms_) > (double)stale_reset_ms_) {
        acquired_ = false; presence_streak_ = 0; drop_streak_ = 0;
    }
    last_run_ms_ = now_ms;

    const float bw = bx2 - bx1, bh = by2 - by1;
    if (!std::isfinite(bw) || !std::isfinite(bh) || !(bw > 0.0f) || !(bh > 0.0f)) {
        NoteMiss();
        return result;
    }
    const int   side    = (cam_w < cam_h) ? cam_w : cam_h;
    const int   cx      = (int)(0.5f * (bx1 + bx2));
    const int   cy      = (int)(0.5f * (by1 + by2));
    int         crop_sz = (int)std::max(bw, bh);
    crop_sz = std::max(80, std::min(side, crop_sz));
    return RunCropGated(bgr_cam, cam_w, cam_h, cx, cy, crop_sz, 0.0f, /*elbow_vis=*/false);
}

// Shared crop → infer → 2-pass refine → hysteresis gate. Callers (Run / RunFromBox) chose the
// crop and already did the staleness reset + input finite-gates.
HandDetection HandLandmarkDetector::RunCropGated(const uint8_t* bgr_cam, int cam_w, int cam_h,
                                                 int cx1, int cy1, int crop_sz, float rot_rad,
                                                 bool elbow_vis)
{
    HandDetection result{};
    result.valid   = false;
    result.rot_rad = 0.0f;
    if (cx1 < 0 || cx1 >= cam_w || cy1 < 0 || cy1 >= cam_h) { NoteMiss(); return result; }

    const double t0 = hand_now_ms();

    // ── Pass 1: localize from the pose-wrist crop ───────────────────────────────────────────
    HandLm lm1[21];
    float  pres1 = 1.0f;
    if (!InferCrop(bgr_cam, cam_w, cam_h, cx1, cy1, crop_sz, rot_rad, lm1, pres1)) {
        last_ms_ = (float)(hand_now_ms() - t0);
        NoteMiss();
        return result;
    }

    // Adopt pass 1 as the result unless the refine pass produces a better-centred/sized crop.
    int     fcrop = crop_sz, fcx = cx1, fcy = cy1;
    float   frot  = rot_rad, fpres = pres1;
    HandLm* flm   = lm1;
    HandLm  lm2[21];

    // ── Pass 2 (refine): re-crop on the hand itself ─────────────────────────────────────────
    // The pose-wrist crop is centred on the wrist and sized from the (foreshortening-prone)
    // forearm, so up close / fingers-up the hand sits high and clipped → box drawn low and skeleton
    // too small. Re-crop on the bounding box of landmarks 1..20 (palm + fingers, EXCLUDING the wrist
    // landmark 0): the model tends to drop landmark 0 down onto the forearm, and including it would
    // drag the crop down so the next pass keeps seeing forearm — a self-reinforcing wrist-low loop.
    // Framing on palm+fingers keeps the real wrist near the bottom edge. Size = span × margin (may
    // grow to the frame short side so close hands aren't clipped), oriented by the wrist→middle-MCP
    // axis. Single pass, no cross-frame state → no temporal shrink-trap. The refined pass is only
    // adopted when its presence is at least pass-1's, so it can't degrade an already-good far/level
    // hand (or a noisy upsample of a tiny far hand).
    if (refine_enabled_) {
        const float cs1 = (float)crop_sz;
        const float ox  = (float)(cx1 - crop_sz / 2);   // pass-1 crop origin in camera px
        const float oy  = (float)(cy1 - crop_sz / 2);
        float minx = 1e30f, miny = 1e30f, maxx = -1e30f, maxy = -1e30f;
        for (int i = 1; i < 21; ++i) {              // exclude wrist (0)
            const float px = ox + lm1[i].x * cs1;
            const float py = oy + lm1[i].y * cs1;
            minx = std::min(minx, px); maxx = std::max(maxx, px);
            miny = std::min(miny, py); maxy = std::max(maxy, py);
        }
        const float span = std::max(maxx - minx, maxy - miny);
        if (span > 20.0f) {                          // skip tiny/noisy far hands
            const int side  = (cam_w < cam_h) ? cam_w : cam_h;
            int   crop2 = (int)(span * refine_margin_);
            crop2 = std::max(80, std::min(side, crop2));
            const int cx2 = (int)(0.5f * (minx + maxx));
            const int cy2 = (int)(0.5f * (miny + maxy));
            // Orient by the hand axis wrist(0)→middle-MCP(9); keep pass-1 rot if degenerate.
            float rot2 = rot_rad;
            const float hx = (lm1[9].x - lm1[0].x) * cs1;
            const float hy = (lm1[9].y - lm1[0].y) * cs1;
            if ((hx * hx + hy * hy) > 25.0f)
                rot2 = atan2f(hy, hx) + float(M_PI) / 2.0f;
            float pres2 = 1.0f;
            // Adopt pass 2 only if it's at least as confident as pass 1 (NaN-safe: a failed pass-2
            // presence read is NaN → `>=` false → keep pass 1).
            if (InferCrop(bgr_cam, cam_w, cam_h, cx2, cy2, crop2, rot2, lm2, pres2) &&
                (pres2 >= pres1)) {
                fcrop = crop2; fcx = cx2; fcy = cy2; frot = rot2; fpres = pres2; flm = lm2;
            }
        }
    }

    last_ms_ = (float)(hand_now_ms() - t0);

    for (int i = 0; i < 21; ++i) result.lm[i] = flm[i];
    result.crop_x    = fcx - fcrop / 2;
    result.crop_y    = fcy - fcrop / 2;
    result.crop_size = fcrop;
    result.rot_rad   = frot;

    // ── Presence (hand probability) ─────────────────────────────────────────────────────────
    // Conservatively-calibrated [0,1] hand score (no presence output → 1.0 = old-branch parity).
    // InferCrop already finite-gated the landmarks; fail-closed here on a non-finite presence
    // scalar (never emit on NaN/Inf, even inside the grace window) but age the gate toward drop.
    float presence = fpres;
    if (!std::isfinite(presence)) {
        NoteMiss();
        result.valid = false;
        return result;
    }

    // ── Temporal-hysteresis gate ────────────────────────────────────────────────────────────
    // A single fixed threshold sat inside the real-hand distribution and clipped true detections.
    // Instead: ACQUIRE needs `acquire_frames_` consecutive frames ≥ acquire (a lone no-hand spike
    // never acquires → no phantom); once acquired, MAINTAIN until `drop_frames_` consecutive frames
    // < floor (grace smooths brief dropouts). The low floor restores old-branch detection rate.
    // Misses (early returns above + the wall-clock staleness reset at the top of Run) age this same
    // state via NoteMiss(), so `acquired_` can never get stuck across a gap of unusable frames.
    const bool above_acquire = (presence >= presence_acquire_);
    const bool above_floor   = (presence >= presence_floor_);
    bool emit;
    if (!acquired_) {
        presence_streak_ = above_acquire ? (presence_streak_ + 1) : 0;
        if (presence_streak_ >= acquire_frames_) {
            acquired_    = true;
            drop_streak_ = 0;
            emit         = true;
        } else {
            emit = false;
        }
    } else {
        if (above_floor) {
            drop_streak_ = 0;
            emit         = true;
        } else if (++drop_streak_ >= drop_frames_) {
            acquired_        = false;
            presence_streak_ = 0;
            emit             = false;
        } else {
            emit = true;   // within grace window → keep drawing
        }
    }

    const bool refined = (flm == lm2);
    if (lm_debug_) {
        fprintf(stderr,
                "[HandLM] presence=%.2f crop1=%d crop=%d refined=%d elbow=%d acq=%d "
                "streak=%d drop=%d emit=%d\n",
                presence, crop_sz, fcrop, (int)refined, (int)elbow_vis, (int)acquired_,
                presence_streak_, drop_streak_, (int)emit);
    } else {
        static uint32_t dbg = 0;
        if ((dbg++ % 30u) == 0u)
            fprintf(stderr, "[HandLM] crop1=%d crop=%d refined=%d presence=%.2f elbow=%d acq=%d\n",
                    crop_sz, fcrop, (int)refined, presence, (int)elbow_vis, (int)acquired_);
    }

    result.valid = emit;
    return result;
}

} // namespace AI
