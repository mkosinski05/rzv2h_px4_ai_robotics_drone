/**
 * @file hand_overlay.h
 * @brief Lightweight hand-landmark overlay struct for the QGC video stream.
 *
 * Decouples the draw/stream path from the DRP-AI hand detector: HandDetection
 * (hand_landmark_detector.h) drags MeraDrpRuntimeWrapper.h, so draw_utils.h and
 * gst_h264_streamer.cpp must NOT include it. ai_thread.cpp converts each
 * HandDetection → HandOverlay right after snapshotting under the inference lock,
 * and passes the lightweight copies to SendFrame.
 *
 * Coordinates: lm[i] is crop-normalised [0,1], already un-rotated to camera-aligned
 * crop space by the detector (hand_landmark_detector.cpp un-rotate step), so the
 * camera pixel is simply:  cam_x = crop_x + lm[i][0] * crop_size.
 */
#ifndef AI_HAND_OVERLAY_H
#define AI_HAND_OVERLAY_H

namespace AI {

struct HandOverlay {
    int   crop_x{0};
    int   crop_y{0};
    int   crop_size{0};
    float lm[21][2]{};   // [i][0]=x, [i][1]=y, crop-normalised [0,1]
};

// All yolox hand detections this frame (camera pixels), so HAND view can draw every hand as a
// selectable box (like PERSON view's person boxes); only the selected hand also gets a skeleton.
struct HandBoxOverlay {
    float x1{0}, y1{0}, x2{0}, y2{0};
    float score{0};
    bool  selected{false};   // the processed hand — its box+skeleton are drawn by the skeleton path
};

}  // namespace AI

#endif  // AI_HAND_OVERLAY_H
