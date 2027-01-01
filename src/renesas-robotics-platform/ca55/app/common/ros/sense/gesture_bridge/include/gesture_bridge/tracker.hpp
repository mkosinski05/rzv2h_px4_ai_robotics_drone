// IoU tracker — assigns sticky integer track_ids to person bboxes across
// frames. Header-only; behaviour mirrors the Python implementation that
// shipped in the previous gesture_bridge build.
#pragma once

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace gesture_bridge {

struct BBox {
  int32_t x{0};
  int32_t y{0};
  int32_t w{0};
  int32_t h{0};
};

inline double bbox_iou(const BBox& a, const BBox& b) {
  if (a.w <= 0 || a.h <= 0 || b.w <= 0 || b.h <= 0) return 0.0;
  const int32_t ax2 = a.x + a.w;
  const int32_t ay2 = a.y + a.h;
  const int32_t bx2 = b.x + b.w;
  const int32_t by2 = b.y + b.h;
  const int32_t ix1 = std::max(a.x, b.x);
  const int32_t iy1 = std::max(a.y, b.y);
  const int32_t ix2 = std::min(ax2, bx2);
  const int32_t iy2 = std::min(ay2, by2);
  const int32_t iw = std::max(0, ix2 - ix1);
  const int32_t ih = std::max(0, iy2 - iy1);
  const double inter = static_cast<double>(iw) * static_cast<double>(ih);
  const double uni   = static_cast<double>(a.w) * a.h +
                       static_cast<double>(b.w) * b.h - inter;
  if (uni <= 0.0) return 0.0;
  return inter / uni;
}

class IouTracker {
public:
  using Clock = std::chrono::steady_clock;

  // iou_min: minimum IoU to consider a match.
  // stale: tracks not seen for longer than this are dropped.
  IouTracker(double iou_min, std::chrono::duration<double> stale)
      : iou_min_(iou_min), stale_(stale) {}

  void set_params(double iou_min, std::chrono::duration<double> stale) {
    iou_min_ = iou_min;
    stale_ = stale;
  }

  // Returns one track id per input bbox, in the same order, after pruning
  // stale tracks and greedy IoU matching against survivors.
  std::vector<uint32_t> assign(const std::vector<BBox>& bboxes) {
    const auto now = Clock::now();
    purge_stale(now);

    std::vector<uint32_t> assigned_ids(bboxes.size(), 0);
    std::vector<bool> used(tracks_.size(), false);
    std::vector<uint32_t> track_ids;
    track_ids.reserve(tracks_.size());
    for (const auto& kv : tracks_) track_ids.push_back(kv.first);

    for (size_t i = 0; i < bboxes.size(); ++i) {
      double best_iou = iou_min_;
      size_t best_idx = static_cast<size_t>(-1);
      for (size_t j = 0; j < track_ids.size(); ++j) {
        if (used[j]) continue;
        const double score = bbox_iou(bboxes[i], tracks_.at(track_ids[j]).bbox);
        if (score >= best_iou) {
          best_iou = score;
          best_idx = j;
        }
      }
      uint32_t tid;
      if (best_idx == static_cast<size_t>(-1)) {
        tid = next_track_id_++;
      } else {
        tid = track_ids[best_idx];
        used[best_idx] = true;
      }
      tracks_[tid] = {bboxes[i], now};
      assigned_ids[i] = tid;
    }
    return assigned_ids;
  }

private:
  struct Track {
    BBox bbox;
    Clock::time_point last_seen;
  };

  void purge_stale(Clock::time_point now) {
    for (auto it = tracks_.begin(); it != tracks_.end();) {
      if (now - it->second.last_seen > stale_) {
        it = tracks_.erase(it);
      } else {
        ++it;
      }
    }
  }

  std::unordered_map<uint32_t, Track> tracks_;
  uint32_t next_track_id_{1};
  double iou_min_;
  std::chrono::duration<double> stale_;
};

}  // namespace gesture_bridge
