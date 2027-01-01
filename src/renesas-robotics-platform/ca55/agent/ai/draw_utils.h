/**
 * @file draw_utils.h
 * @brief Shared drawing utilities for BGR frame annotation (no OpenCV dependency)
 *
 * Provides lightweight pixel-level drawing functions for bounding boxes,
 * text labels, and detection overlays on raw BGR888 buffers.
 *
 * Extracted from ai_camera_test.cpp for reuse across ai_camera_test and
 * image_streamer modules.
 */
#ifndef AI_DRAW_UTILS_H
#define AI_DRAW_UTILS_H

#include "obstacle_processor.h"
#include "hand_overlay.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

namespace AI {

/* ── Lock hint passed from streamer to draw_detections_mapped ─────── */
struct LockHint {
    bool     active = false;
    uint32_t id     = 0;
    float    x1 = 0, y1 = 0, x2 = 0, y2 = 0;   // pixel coords, cam frame
};

/* ── Pixel-level drawing ──────────────────────────────────────────── */

inline void draw_pixel(uint8_t* bgr, int w, int h, int x, int y,
                        uint8_t r, uint8_t g, uint8_t b)
{
    if (x < 0 || x >= w || y < 0 || y >= h) return;
    bgr[(y * w + x) * 3 + 0] = b;
    bgr[(y * w + x) * 3 + 1] = g;
    bgr[(y * w + x) * 3 + 2] = r;
}

inline void draw_rect(uint8_t* bgr, int w, int h,
                       int x1, int y1, int x2, int y2,
                       uint8_t r, uint8_t g, uint8_t b, int thickness = 2)
{
    for (int t = 0; t < thickness; ++t) {
        for (int x = x1 - t; x <= x2 + t; ++x) {
            draw_pixel(bgr, w, h, x, y1 - t, r, g, b);
            draw_pixel(bgr, w, h, x, y2 + t, r, g, b);
        }
        for (int y = y1 - t; y <= y2 + t; ++y) {
            draw_pixel(bgr, w, h, x1 - t, y, r, g, b);
            draw_pixel(bgr, w, h, x2 + t, y, r, g, b);
        }
    }
}

/* ── Minimal 5x7 bitmap font (digits 0-9, A-Z) ───────────────────── */

inline const uint8_t (*mini_font())[5]
{
    static const uint8_t FONT[][5] = {
        /* 0 */ {0x7C,0xA2,0x92,0x8A,0x7C}, /* 1 */ {0x00,0x84,0xFE,0x80,0x00},
        /* 2 */ {0xC4,0xA2,0x92,0x92,0x8C}, /* 3 */ {0x44,0x82,0x92,0x92,0x6C},
        /* 4 */ {0x30,0x28,0x24,0xFE,0x20}, /* 5 */ {0x4E,0x8A,0x8A,0x8A,0x72},
        /* 6 */ {0x78,0x94,0x92,0x92,0x60}, /* 7 */ {0x02,0xE2,0x12,0x0A,0x06},
        /* 8 */ {0x6C,0x92,0x92,0x92,0x6C}, /* 9 */ {0x0C,0x92,0x92,0x52,0x3C},
        /* A */ {0xFC,0x12,0x12,0x12,0xFC}, /* B */ {0xFE,0x92,0x92,0x92,0x6C},
        /* C */ {0x7C,0x82,0x82,0x82,0x44}, /* D */ {0xFE,0x82,0x82,0x82,0x7C},
        /* E */ {0xFE,0x92,0x92,0x92,0x82}, /* F */ {0xFE,0x12,0x12,0x12,0x02},
        /* G */ {0x7C,0x82,0x92,0x92,0x74}, /* H */ {0xFE,0x10,0x10,0x10,0xFE},
        /* I */ {0x00,0x82,0xFE,0x82,0x00}, /* J */ {0x40,0x80,0x82,0x7E,0x02},
        /* K */ {0xFE,0x10,0x28,0x44,0x82}, /* L */ {0xFE,0x80,0x80,0x80,0x80},
        /* M */ {0xFE,0x04,0x18,0x04,0xFE}, /* N */ {0xFE,0x08,0x10,0x20,0xFE},
        /* O */ {0x7C,0x82,0x82,0x82,0x7C}, /* P */ {0xFE,0x12,0x12,0x12,0x0C},
        /* Q */ {0x7C,0x82,0xA2,0x42,0xBC}, /* R */ {0xFE,0x12,0x32,0x52,0x8C},
        /* S */ {0x4C,0x92,0x92,0x92,0x64}, /* T */ {0x02,0x02,0xFE,0x02,0x02},
        /* U */ {0x7E,0x80,0x80,0x80,0x7E}, /* V */ {0x3E,0x40,0x80,0x40,0x3E},
        /* W */ {0x7E,0x80,0x70,0x80,0x7E}, /* X */ {0xC6,0x28,0x10,0x28,0xC6},
        /* Y */ {0x06,0x08,0xF0,0x08,0x06}, /* Z */ {0xC2,0xA2,0x92,0x8A,0x86},
    };
    return FONT;
}

inline void draw_char(uint8_t* bgr, int w, int h, int cx, int cy,
                       char ch, uint8_t r, uint8_t g, uint8_t b)
{
    int idx = -1;
    if (ch >= '0' && ch <= '9') idx = ch - '0';
    else if (ch >= 'A' && ch <= 'Z') idx = ch - 'A' + 10;
    else if (ch >= 'a' && ch <= 'z') idx = ch - 'a' + 10;
    else return; // skip spaces, punctuation

    if (idx < 0 || idx >= 36) return;

    const auto* font = mini_font();
    for (int col = 0; col < 5; ++col) {
        uint8_t bits = font[idx][col];
        for (int row = 0; row < 7; ++row) {
            if (bits & (1 << (row + 1))) {
                draw_pixel(bgr, w, h, cx + col, cy + row, r, g, b);
            }
        }
    }
}

inline void draw_text(uint8_t* bgr, int w, int h, int x, int y,
                       const char* text, uint8_t r, uint8_t g, uint8_t b)
{
    for (int i = 0; text[i]; ++i) {
        draw_char(bgr, w, h, x + i * 6, y, text[i], r, g, b);
    }
}

/* ── Per-class colors (RGB) ───────────────────────────────────────── */

inline const uint8_t (*class_colors())[3]
{
    static const uint8_t COLORS[][3] = {
        {255,0,0}, {0,255,0}, {0,0,255}, {255,255,0},
        {255,0,255}, {0,255,255}, {128,255,0}, {255,128,0},
        {0,128,255}, {128,0,255}, {255,0,128}, {0,255,128},
    };
    return COLORS;
}

/* ── Safe float→int for overlay coords ─────────────────────────── */
// Model output (bbox / keypoints) can be NaN/Inf or finite-but-huge; (int)NaN, (int)Inf and
// (int)>INT_MAX are UB. Validate finite + a frame-relative bound BEFORE the cast; return false
// to skip drawing that element. `lim` should be a few× the frame dimension (far below INT_MAX).
inline bool safe_to_int(float v, float lim, int& out) {
    if (!std::isfinite(v) || v <= -lim || v >= lim) return false;
    out = (int)v;
    return true;
}

/* ── Draw detections in model-space coordinates (640x640) ──────── */

inline void draw_detections_on_bgr(uint8_t* bgr, int w, int h,
                                     const std::vector<Detection>& dets)
{
    const auto* colors = class_colors();
    const float lim = 8.0f * (float)((w > h) ? w : h);
    for (const auto& d : dets) {
        int x1, y1, x2, y2;
        if (!safe_to_int(d.bbox.x1, lim, x1) || !safe_to_int(d.bbox.y1, lim, y1) ||
            !safe_to_int(d.bbox.x2, lim, x2) || !safe_to_int(d.bbox.y2, lim, y2)) continue;
        int ci = d.class_id % 12;
        uint8_t r = colors[ci][0], g = colors[ci][1], b = colors[ci][2];

        draw_rect(bgr, w, h, x1, y1, x2, y2, r, g, b, 2);

        char label[64];
        int pct;
        if (!safe_to_int(d.confidence * 100.0f, 1.0e4f, pct)) pct = 0;  // non-finite conf → 0%
        snprintf(label, sizeof(label), "%s %d",
                 coco_label(d.class_id), pct);

        int lw = (int)strlen(label) * 6 + 2;
        for (int ly = y1 - 9; ly < y1 - 1; ++ly)
            for (int lx = x1; lx < x1 + lw && lx < w; ++lx)
                draw_pixel(bgr, w, h, lx, ly, r, g, b);

        draw_text(bgr, w, h, x1 + 1, y1 - 8, label, 255, 255, 255);
    }
}

/* ── Thin line (Bresenham) ─────────────────────────────────────────── */

inline void draw_line(uint8_t* bgr, int w, int h,
                       int x0, int y0, int x1, int y1,
                       uint8_t r, uint8_t g, uint8_t b)
{
    int dx = std::abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int dy = -std::abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    for (;;) {
        draw_pixel(bgr, w, h, x0, y0, r, g, b);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

/* ── COCO-17 pose skeleton mapped from model space to camera frame ─── */

inline void draw_pose_skeleton_mapped(uint8_t* bgr, int cam_w, int cam_h,
                                       const std::vector<Detection>& dets,
                                       int model_size,
                                       float vis_thresh = 0.5f)  // 0.5: drop low-conf keypoints of
                                       // off-frame body parts (e.g. when only an arm is in view) so
                                       // the model's guessed other-arm chain doesn't draw a 2nd
                                       // skeleton over the visible limb.
{
    // COCO-17 skeleton: pairs of keypoint indices
    static constexpr int SKEL[][2] = {
        {0,1},{0,2},{1,3},{2,4},        // head
        {5,6},{5,7},{7,9},{6,8},{8,10}, // arms
        {5,11},{6,12},{11,12},          // torso
        {11,13},{13,15},{12,14},{14,16} // legs
    };
    static constexpr int NUM_SKEL = sizeof(SKEL) / sizeof(SKEL[0]);

    // Per-body-part colors (RGB): head=yellow, arms=cyan, torso=white, legs=lime
    static constexpr uint8_t SKEL_RGB[NUM_SKEL][3] = {
        {255,255,0},{255,255,0},{255,255,0},{255,255,0},   // head
        {255,255,255},{0,255,255},{0,255,255},              // left arm
        {255,128,0},{255,128,0},                           // right arm
        {255,255,255},{255,255,255},{255,255,255},          // torso
        {0,255,0},{0,255,0},{128,255,128},{128,255,128}    // legs
    };

    const float sx = (float)cam_w / (float)model_size;
    const float sy = (float)cam_h / (float)model_size;
    const float lim = 8.0f * (float)((cam_w > cam_h) ? cam_w : cam_h);

    for (const auto& d : dets) {
        // Keypoint dots
        for (int k = 0; k < 17; ++k) {
            if (d.kps[k][2] < vis_thresh) continue;
            int px, py;
            if (!safe_to_int(d.kps[k][0] * sx, lim, px) ||
                !safe_to_int(d.kps[k][1] * sy, lim, py)) continue;
            for (int dy = -2; dy <= 2; ++dy)
                for (int dx = -2; dx <= 2; ++dx)
                    draw_pixel(bgr, cam_w, cam_h, px+dx, py+dy, 0, 255, 0);
        }
        // Skeleton lines
        for (int i = 0; i < NUM_SKEL; ++i) {
            int a = SKEL[i][0], b = SKEL[i][1];
            if (d.kps[a][2] < vis_thresh || d.kps[b][2] < vis_thresh) continue;
            int ax, ay, bx, by;
            if (!safe_to_int(d.kps[a][0] * sx, lim, ax) || !safe_to_int(d.kps[a][1] * sy, lim, ay) ||
                !safe_to_int(d.kps[b][0] * sx, lim, bx) || !safe_to_int(d.kps[b][1] * sy, lim, by)) continue;
            draw_line(bgr, cam_w, cam_h, ax, ay, bx, by,
                      SKEL_RGB[i][0], SKEL_RGB[i][1], SKEL_RGB[i][2]);
        }
    }
}

/**
 * Draw the MediaPipe 21-keypoint hand skeleton + crop box for each detected hand.
 *
 * Landmarks are crop-normalised [0,1], already un-rotated to camera-aligned crop
 * space by the detector, so the camera pixel is a direct affine map:
 *   cam_x = crop_x + lm[i][0] * crop_size,  cam_y = crop_y + lm[i][1] * crop_size.
 *
 * Per-point/line clamping is handled by draw_pixel/draw_line (both bounds-check).
 * A hand whose crop rect lies entirely outside the frame is skipped (producer does
 * not clamp the crop region).
 */
// Forward decl (defined below, after the pose/hand draws) so the hand box can use it too.
inline void draw_corner_marks(uint8_t* bgr, int w, int h, int x1, int y1, int x2, int y2,
                              uint8_t r, uint8_t g, uint8_t b, int thickness);

inline void draw_hand_skeleton_mapped(uint8_t* bgr, int cam_w, int cam_h,
                                       const std::vector<HandOverlay>& hands,
                                       bool corner_marks = false, bool locked = false,
                                       bool draw_skel = true, bool draw_box = true)
{
    // Locked hand box = #13EA92 (19,234,146) DJI-style green; otherwise magenta.
    const uint8_t bx_r = locked ? 19 : 255, bx_g = locked ? 234 : 0, bx_b = locked ? 146 : 255;
    // MediaPipe hand connections (finger chains + palm arch). {0,5} belongs to the index
    // chain; the palm arch reuses 5-9-13-17 + 0-17 (no duplicate 0-5 edge).
    static constexpr int HAND_CONN[][2] = {
        {0,1},{1,2},{2,3},{3,4},        // thumb
        {0,5},{5,6},{6,7},{7,8},        // index
        {9,10},{10,11},{11,12},         // middle
        {13,14},{14,15},{15,16},        // ring
        {17,18},{18,19},{19,20},        // pinky
        {5,9},{9,13},{13,17},{0,17}     // palm arch
    };
    static constexpr int NUM_CONN = sizeof(HAND_CONN) / sizeof(HAND_CONN[0]);
    // Frame-relative coordinate bound: well past the visible frame so legitimate slightly-OOB
    // landmarks still draw, but tight enough that a finite-but-corrupt landmark can't spawn a
    // hundred-thousand-pixel draw_line (CPU spike) — and far below int-overflow range.
    const float coord_max = 8.0f * (float)((cam_w > cam_h) ? cam_w : cam_h);
    const int   crop_max  = 8 * ((cam_w > cam_h) ? cam_w : cam_h);

    for (const auto& hnd : hands) {
        // crop_size + crop_x/y sane (bound all three so x0+crop_size below can't overflow int
        // for a bogus externally-constructed HandOverlay; the real producer is already tame).
        if (hnd.crop_size <= 0 || hnd.crop_size > crop_max) continue;
        if (hnd.crop_x < -crop_max || hnd.crop_x > crop_max ||
            hnd.crop_y < -crop_max || hnd.crop_y > crop_max) continue;
        const int x0 = hnd.crop_x, y0 = hnd.crop_y;
        const int x1 = x0 + hnd.crop_size, y1 = y0 + hnd.crop_size;
        // Skip if the crop rect is entirely outside the frame.
        if (x1 < 0 || y1 < 0 || x0 >= cam_w || y0 >= cam_h) continue;

        const float cs = (float)hnd.crop_size;
        // Map each landmark to integer camera pixels with a finite+range guard BEFORE the
        // float→int cast (a NaN/Inf landmark would otherwise be UB; draw_pixel can't undo it).
        int  ix[21], iy[21];
        bool ok[21];
        for (int i = 0; i < 21; ++i) {
            const float fx = hnd.crop_x + hnd.lm[i][0] * cs;
            const float fy = hnd.crop_y + hnd.lm[i][1] * cs;
            ok[i] = std::isfinite(fx) && std::isfinite(fy) &&
                    fx > -coord_max && fx < coord_max && fy > -coord_max && fy < coord_max;
            ix[i] = ok[i] ? (int)fx : 0;
            iy[i] = ok[i] ? (int)fy : 0;
        }

        // Magenta box = the LANDMARK bounding box (snug around the visible hand), NOT the crop
        // rect. The crop is intentionally ~2× the hand (tracking margin) and can grow to the frame
        // short side up close, so drawing the crop made the box look oversized and balloon off the
        // frame edge while the hand was still fully visible. The landmark bbox fits the hand.
        int lminx = 1 << 30, lminy = 1 << 30, lmaxx = -(1 << 30), lmaxy = -(1 << 30);
        for (int i = 0; i < 21; ++i) {
            if (!ok[i]) continue;
            lminx = std::min(lminx, ix[i]); lmaxx = std::max(lmaxx, ix[i]);
            lminy = std::min(lminy, iy[i]); lmaxy = std::max(lmaxy, iy[i]);
        }
        if (draw_box && lmaxx > lminx && lmaxy > lminy) {
            const int padx = (lmaxx - lminx) / 12, pady = (lmaxy - lminy) / 12;  // ~8% so fingertips aren't clipped
            if (corner_marks)
                draw_corner_marks(bgr, cam_w, cam_h, lminx - padx, lminy - pady,
                                  lmaxx + padx, lmaxy + pady, bx_r, bx_g, bx_b, 2);
            else
                draw_rect(bgr, cam_w, cam_h, lminx - padx, lminy - pady,
                          lmaxx + padx, lmaxy + pady, bx_r, bx_g, bx_b);
        }

        // Skeleton (connections + keypoints) is the toggleable part; the box above always draws.
        if (draw_skel) {
            // Connections (green) — only when both endpoints are valid.
            for (int c = 0; c < NUM_CONN; ++c) {
                const int a = HAND_CONN[c][0], b = HAND_CONN[c][1];
                if (!ok[a] || !ok[b]) continue;
                draw_line(bgr, cam_w, cam_h, ix[a], iy[a], ix[b], iy[b], 0, 255, 0);
            }
            // Keypoint dots (red): 3x3 around each valid landmark.
            for (int i = 0; i < 21; ++i) {
                if (!ok[i]) continue;
                for (int dy = -1; dy <= 1; ++dy)
                    for (int dx = -1; dx <= 1; ++dx)
                        draw_pixel(bgr, cam_w, cam_h, ix[i] + dx, iy[i] + dy, 255, 0, 0);
            }
        }
    }
}

/**
 * Draw detections, mapping bbox coordinates from model input space back to
 * the camera frame.
 *
 * Detections are in model input space (model_size x model_size, e.g. 640x640).
 * The camera frame is cam_w x cam_h (e.g. 640x480).
 *
 * The DRP-AI preprocess pipeline uses `resize_hwc` (full stretch resize),
 * confirmed by drp_param_info.txt of the YOLOv8n model:
 *   IMG_IWIDHT=640 IMG_IHEIGHT=480 → IMG_OWIDTH=640 IMG_OHEIGHT=640
 * It does NOT letterbox-pad. Therefore mapping is independent X/Y scaling:
 *   x_cam = x_model * (cam_w / model_size)
 *   y_cam = y_model * (cam_h / model_size)
 *
 * Earlier versions assumed letterbox padding and subtracted pad_top, which
 * produced bbox that overshot ±(model_size - cam_h)/2 px on top and bottom.
 */
// DJI-style box: draw only the four L-shaped corners instead of a full rectangle.
// Arm length ≈ 20% of the shorter side (clamped); bars are filled via the bounds-checked
// draw_pixel, so coordinates outside the frame are safely skipped.
inline void draw_corner_marks(uint8_t* bgr, int w, int h,
                              int x1, int y1, int x2, int y2,
                              uint8_t r, uint8_t g, uint8_t b, int thickness)
{
    const int bw = x2 - x1, bh = y2 - y1;
    if (bw <= 0 || bh <= 0) return;
    const int shorter = bw < bh ? bw : bh;
    int len = shorter / 5;                       // arm ≈ 20% of the shorter side
    if (len > 40) len = 40;
    if (len * 2 > shorter) len = shorter / 2;    // tiny box: cap so opposite arms never meet/overlap
    if (len < 1) return;                         // box too small to mark
    int t = thickness < 1 ? 1 : thickness;
    auto bar = [&](int bx1, int by1, int bx2, int by2) {
        for (int y = by1; y < by2; ++y)
            for (int x = bx1; x < bx2; ++x)
                draw_pixel(bgr, w, h, x, y, r, g, b);
    };
    bar(x1, y1, x1 + len, y1 + t);  bar(x1, y1, x1 + t, y1 + len);  // top-left
    bar(x2 - len, y1, x2, y1 + t);  bar(x2 - t, y1, x2, y1 + len);  // top-right
    bar(x1, y2 - t, x1 + len, y2);  bar(x1, y2 - len, x1 + t, y2);  // bottom-left
    bar(x2 - len, y2 - t, x2, y2);  bar(x2 - t, y2 - len, x2, y2);  // bottom-right
}

// Draw every yolox hand box (HAND view) so the operator can see all hands and click to select one.
// Magenta candidates; the selected/processed hand is drawn separately (green box + skeleton) by
// draw_hand_skeleton_mapped and overpaints its candidate here.
inline void draw_hand_boxes_mapped(uint8_t* bgr, int cam_w, int cam_h,
                                   const std::vector<HandBoxOverlay>& boxes, bool corner_marks,
                                   float shrink = 1.0f, bool only_selected = false)
{
    if (!(shrink > 0.1f) || shrink > 1.0f) shrink = 1.0f;   // guard
    for (const auto& b : boxes) {
        if (only_selected && !b.selected) continue;   // locked → draw ONLY the locked hand's box
        if (!std::isfinite(b.x1) || !std::isfinite(b.y1) ||
            !std::isfinite(b.x2) || !std::isfinite(b.y2)) continue;
        // Shrink the yolox box toward its centre so the drawn box hugs the hand (the raw detector
        // box runs a little loose). Click resolution still uses the full box, so picking is easy.
        const float cx = 0.5f * (b.x1 + b.x2), cy = 0.5f * (b.y1 + b.y2);
        const float hw = 0.5f * (b.x2 - b.x1) * shrink, hh = 0.5f * (b.y2 - b.y1) * shrink;
        const int x1 = (int)(cx - hw), y1 = (int)(cy - hh);
        const int x2 = (int)(cx + hw), y2 = (int)(cy + hh);
        if (x2 <= x1 || y2 <= y1) continue;
        // Followed hand = DJI-green (#13EA92); other candidates = magenta.
        const uint8_t r = b.selected ? 19  : 255;
        const uint8_t g = b.selected ? 234 : 0;
        const uint8_t bl = b.selected ? 146 : 255;
        if (corner_marks) draw_corner_marks(bgr, cam_w, cam_h, x1, y1, x2, y2, r, g, bl, 2);
        else              draw_rect(bgr, cam_w, cam_h, x1, y1, x2, y2, r, g, bl, 2);
    }
}

inline void draw_detections_mapped(uint8_t* bgr, int cam_w, int cam_h,
                                     const std::vector<Detection>& dets,
                                     int model_size,
                                     const LockHint& lock = LockHint{},
                                     bool corner_marks = false,
                                     float conf_min = 0.0f)
{
    const float scale_x = (float)cam_w / (float)model_size;
    const float scale_y = (float)cam_h / (float)model_size;
    const auto* colors = class_colors();

    const float lim = 8.0f * (float)((cam_w > cam_h) ? cam_w : cam_h);
    for (const auto& d : dets) {
        int x1, y1, x2, y2;
        if (!safe_to_int(d.bbox.x1 * scale_x, lim, x1) ||
            !safe_to_int(d.bbox.y1 * scale_y, lim, y1) ||
            !safe_to_int(d.bbox.x2 * scale_x, lim, x2) ||
            !safe_to_int(d.bbox.y2 * scale_y, lim, y2)) continue;

        // Clamp to camera frame
        if (x1 < 0) x1 = 0;
        if (y1 < 0) y1 = 0;
        if (x2 >= cam_w) x2 = cam_w - 1;
        if (y2 >= cam_h) y2 = cam_h - 1;
        if (x1 >= x2 || y1 >= y2) continue; // fully outside

        // Check if this detection is the locked target (IoU > 0.3 with lock bbox).
        // IoU is ~6 FLOPs per detection; negligible vs H.265 encode cost at 30 fps.
        // Two sources of truth (tracker bbox vs sidecar bbox) may differ by a few
        // pixels per frame; 0.3 threshold handles this without false-positive risk
        // when two people stand adjacent (typical IoU < 0.1 between non-overlapping boxes).
        bool is_locked = false;
        if (lock.active) {
            float ix1 = std::max((float)x1, lock.x1);
            float iy1 = std::max((float)y1, lock.y1);
            float ix2 = std::min((float)x2, lock.x2);
            float iy2 = std::min((float)y2, lock.y2);
            if (ix1 < ix2 && iy1 < iy2) {
                float inter     = (ix2 - ix1) * (iy2 - iy1);
                float det_area  = (float)(x2 - x1) * (float)(y2 - y1);
                float lock_area = (lock.x2 - lock.x1) * (lock.y2 - lock.y1);
                float iou       = inter / (det_area + lock_area - inter);
                is_locked = (iou > 0.3f);
            }
        }

        // Overlay-only confidence gate (NaN-safe): hide weak/flickery NON-locked detections from the
        // stream. The locked target is always drawn so its cyan box + LOCK label never blink out when
        // detector confidence dips. Does not affect the raw detections sent to active-track/follower.
        if (!is_locked && !(d.confidence >= conf_min)) continue;

        if (is_locked) {
            // Locked target = #13EA92 (19,234,146) — DJI-style green, distinct from class colours.
            if (corner_marks) draw_corner_marks(bgr, cam_w, cam_h, x1, y1, x2, y2, 19, 234, 146, 4);
            else              draw_rect(bgr, cam_w, cam_h, x1, y1, x2, y2, 19, 234, 146, 4);

            char llabel[32];
            snprintf(llabel, sizeof(llabel), "LOCK #%u", lock.id);
            int llw = (int)strlen(llabel) * 6 + 2;
            int lly = y1 - 9;
            if (lly < 0) lly = y2 + 2;
            for (int ly = lly; ly < lly + 8; ++ly)
                for (int lx = x1; lx < x1 + llw && lx < cam_w; ++lx)
                    draw_pixel(bgr, cam_w, cam_h, lx, ly, 6, 70, 44);
            draw_text(bgr, cam_w, cam_h, x1 + 1, lly + 1, llabel, 19, 234, 146);
        } else {
            int ci = d.class_id % 12;
            uint8_t r = colors[ci][0], g = colors[ci][1], b = colors[ci][2];

            if (corner_marks) draw_corner_marks(bgr, cam_w, cam_h, x1, y1, x2, y2, r, g, b, 2);
            else              draw_rect(bgr, cam_w, cam_h, x1, y1, x2, y2, r, g, b, 2);

            char label[64];
            int pct;
            if (!safe_to_int(d.confidence * 100.0f, 1.0e4f, pct)) pct = 0;  // non-finite conf → 0%
            snprintf(label, sizeof(label), "%s %d",
                     coco_label(d.class_id), pct);

            int lw = (int)strlen(label) * 6 + 2;
            int label_y = y1 - 9;
            if (label_y < 0) label_y = y2 + 2;

            for (int ly = label_y; ly < label_y + 8; ++ly)
                for (int lx = x1; lx < x1 + lw && lx < cam_w; ++lx)
                    draw_pixel(bgr, cam_w, cam_h, lx, ly, r, g, b);

            draw_text(bgr, cam_w, cam_h, x1 + 1, label_y + 1, label, 255, 255, 255);
        }
    }
}

} // namespace AI

#endif // AI_DRAW_UTILS_H
