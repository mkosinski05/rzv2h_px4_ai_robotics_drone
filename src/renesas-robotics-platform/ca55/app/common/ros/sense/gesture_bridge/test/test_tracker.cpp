#include <gtest/gtest.h>

#include "gesture_bridge/tracker.hpp"

using gesture_bridge::BBox;
using gesture_bridge::IouTracker;
using gesture_bridge::bbox_iou;

TEST(BBoxIoU, IdenticalIsOne) {
  BBox a{10, 10, 20, 20};
  EXPECT_NEAR(bbox_iou(a, a), 1.0, 1e-9);
}

TEST(BBoxIoU, DisjointIsZero) {
  BBox a{0, 0, 10, 10};
  BBox b{100, 100, 10, 10};
  EXPECT_DOUBLE_EQ(bbox_iou(a, b), 0.0);
}

TEST(BBoxIoU, ZeroAreaIsZero) {
  BBox a{0, 0, 0, 10};
  BBox b{0, 0, 10, 10};
  EXPECT_DOUBLE_EQ(bbox_iou(a, b), 0.0);
}

TEST(IouTracker, NewBoxesGetIncreasingIds) {
  IouTracker t(0.3, std::chrono::duration<double>(1.0));
  std::vector<BBox> boxes = {{0, 0, 10, 10}, {100, 100, 10, 10}};
  auto ids = t.assign(boxes);
  ASSERT_EQ(ids.size(), 2u);
  EXPECT_EQ(ids[0], 1u);
  EXPECT_EQ(ids[1], 2u);
}

TEST(IouTracker, SameBoxKeepsSameIdAcrossFrames) {
  IouTracker t(0.3, std::chrono::duration<double>(1.0));
  std::vector<BBox> f1 = {{50, 50, 30, 30}};
  std::vector<BBox> f2 = {{52, 52, 30, 30}};  // small drift, high IoU
  const auto ids1 = t.assign(f1);
  const auto ids2 = t.assign(f2);
  EXPECT_EQ(ids1[0], ids2[0]);
}

TEST(IouTracker, LowIoUSpawnsNewId) {
  IouTracker t(0.3, std::chrono::duration<double>(1.0));
  std::vector<BBox> f1 = {{0, 0, 10, 10}};
  std::vector<BBox> f2 = {{200, 200, 10, 10}};
  const auto ids1 = t.assign(f1);
  const auto ids2 = t.assign(f2);
  EXPECT_NE(ids1[0], ids2[0]);
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
