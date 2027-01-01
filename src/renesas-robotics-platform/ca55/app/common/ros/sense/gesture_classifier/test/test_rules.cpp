// C++ port of test_rules.py. Same coverage; same fixtures.
#include <gtest/gtest.h>

#include <optional>
#include <set>
#include <vector>

#include "gesture_classifier/geometry.hpp"
#include "gesture_classifier/gesture_ids.hpp"
#include "gesture_classifier/hand_geometry.hpp"
#include "gesture_classifier/rules.hpp"

#include "test_fixtures.hpp"

namespace gc  = gesture_classifier;
namespace fx  = gesture_classifier::test_fixtures;

namespace {

std::vector<gc::HandPt> neutral_hand() {
  std::vector<gc::HandPt> kps(21);
  kps[gc::H_WRIST]      = {0, 0};
  kps[gc::H_THUMB_MCP]  = {10, 0};
  kps[gc::H_THUMB_TIP]  = {12, 0};
  kps[gc::H_INDEX_MCP]  = {0, 10};
  kps[gc::H_INDEX_TIP]  = {0, 12};
  kps[gc::H_MIDDLE_MCP] = {0, 12};
  kps[gc::H_MIDDLE_TIP] = {0, 14};
  kps[gc::H_RING_MCP]   = {-10, 10};
  kps[gc::H_RING_TIP]   = {-10, 12};
  kps[gc::H_PINKY_MCP]  = {-15, 5};
  kps[gc::H_PINKY_TIP]  = {-15, 7};
  return kps;
}

struct Case {
  const char* name;
  std::vector<gc::KP> (*fn)();
  bool (*rule)(const std::vector<gc::KP>&, const gc::PoseCtx&, const gc::Params&);
  uint8_t expected;
};

const std::vector<Case>& rule_cases() {
  static const std::vector<Case> v = {
    {"hover",       fx::hover,       gc::is_hover,       gc::O_T_POSE},
    {"climb",       fx::climb,       gc::is_climb,       gc::O_RIGHT_ARM_RAISED},
    {"descend",     fx::descend,     gc::is_descend,     gc::O_RIGHT_ARM_LOWERED},
    {"yaw_left",    fx::yaw_left,    gc::is_yaw_left,    gc::O_LEFT_ARM_EXTENDED},
    {"yaw_right",   fx::yaw_right,   gc::is_yaw_right,   gc::O_RIGHT_ARM_EXTENDED},
    {"forward",     fx::forward,     gc::is_forward,     gc::O_BOTH_ARMS_FORWARD},
    {"lock_me",     fx::lock_me,     gc::is_lock_me,     gc::O_OPEN_PALM},
    {"unlock",      fx::unlock,      gc::is_unlock,      gc::O_FIST},
    {"land",        fx::land,        gc::is_land,        gc::O_ARMS_CROSSED_CHEST},
    {"rtl",         fx::rtl,         gc::is_rtl,         gc::O_HANDS_ON_HEAD},
    {"orbit_up",    fx::orbit_up,    gc::is_orbit_up,    gc::O_RIGHT_FOREARM_UP},
    {"orbit_down",  fx::orbit_down,  gc::is_orbit_down,  gc::O_RIGHT_FOREARM_DOWN},
    {"orbit_left",  fx::orbit_left,  gc::is_orbit_left,  gc::O_RIGHT_FOREARM_ACROSS_CHEST},
    {"orbit_right", fx::orbit_right, gc::is_orbit_right, gc::O_RIGHT_FOREARM_OUT},
  };
  return v;
}

}  // namespace

TEST(Rules, EachFixtureFiresOwnRule) {
  const gc::Params P{};
  for (const auto& c : rule_cases()) {
    auto kpts = c.fn();
    auto ctx  = gc::build_ctx(kpts, P.conf_threshold);
    ASSERT_TRUE(ctx.has_value()) << c.name;
    EXPECT_TRUE(c.rule(kpts, *ctx, P)) << c.name;
  }
}

TEST(Rules, ClassifyReturnsExpectedUnlessShadowed) {
  // yaw_left fixture is intentionally shadowed by orbit_right priority.
  const gc::Params P{};
  for (const auto& c : rule_cases()) {
    if (std::string(c.name) == "yaw_left") continue;
    auto kpts = c.fn();
    auto ctx  = gc::build_ctx(kpts, P.conf_threshold);
    EXPECT_EQ(gc::classify(kpts, ctx, P), c.expected) << c.name;
  }
}

TEST(Rules, YawLeftFixtureClassifiesAsOrbitRight) {
  const gc::Params P{};
  auto kpts = fx::yaw_left();
  auto ctx  = gc::build_ctx(kpts, P.conf_threshold);
  EXPECT_EQ(gc::classify(kpts, ctx, P), gc::O_RIGHT_FOREARM_OUT);
}

TEST(Rules, LowConfidenceCollapsesCtx) {
  const gc::Params P{};
  for (const auto& c : rule_cases()) {
    auto kpts = fx::low_confidence(c.fn());
    auto ctx  = gc::build_ctx(kpts, P.conf_threshold);
    EXPECT_FALSE(ctx.has_value()) << c.name;
    EXPECT_EQ(gc::classify(kpts, ctx, P), gc::O_NONE) << c.name;
  }
}

TEST(Rules, NeutralIsNone) {
  const gc::Params P{};
  auto kpts = fx::neutral();
  auto ctx  = gc::build_ctx(kpts, P.conf_threshold);
  ASSERT_TRUE(ctx.has_value());
  EXPECT_EQ(gc::classify(kpts, ctx, P), gc::O_NONE);
}

TEST(Rules, HoverVsYawLeft) {
  const gc::Params P{};
  auto kpts = fx::hover();
  auto ctx  = gc::build_ctx(kpts, P.conf_threshold);
  EXPECT_TRUE(gc::is_hover(kpts, *ctx, P));
  EXPECT_FALSE(gc::is_yaw_left(kpts, *ctx, P));
}

TEST(Rules, YawLeftIsNotHover) {
  const gc::Params P{};
  auto kpts = fx::yaw_left();
  auto ctx  = gc::build_ctx(kpts, P.conf_threshold);
  EXPECT_TRUE(gc::is_yaw_left(kpts, *ctx, P));
  EXPECT_FALSE(gc::is_hover(kpts, *ctx, P));
}

TEST(Rules, ClimbVsLockMe) {
  const gc::Params P{};
  auto cl  = fx::climb();
  auto clc = gc::build_ctx(cl, P.conf_threshold);
  EXPECT_TRUE(gc::is_climb(cl, *clc, P));
  EXPECT_FALSE(gc::is_lock_me(cl, *clc, P));

  auto lm  = fx::lock_me();
  auto lmc = gc::build_ctx(lm, P.conf_threshold);
  EXPECT_TRUE(gc::is_lock_me(lm, *lmc, P));
  EXPECT_FALSE(gc::is_climb(lm, *lmc, P));
}

TEST(Rules, LandVsUnlock) {
  const gc::Params P{};
  auto ld  = fx::land();
  auto ldc = gc::build_ctx(ld, P.conf_threshold);
  EXPECT_TRUE(gc::is_land(ld, *ldc, P));
  EXPECT_FALSE(gc::is_unlock(ld, *ldc, P));

  auto ul  = fx::unlock();
  auto ulc = gc::build_ctx(ul, P.conf_threshold);
  EXPECT_TRUE(gc::is_unlock(ul, *ulc, P));
  EXPECT_FALSE(gc::is_land(ul, *ulc, P));
}

TEST(Rules, OrbitUpDoesNotFireClimb) {
  const gc::Params P{};
  auto kpts = fx::orbit_up();
  auto ctx  = gc::build_ctx(kpts, P.conf_threshold);
  EXPECT_TRUE(gc::is_orbit_up(kpts, *ctx, P));
  EXPECT_FALSE(gc::is_climb(kpts, *ctx, P));
}

TEST(Rules, OrbitFamilyDistinct) {
  const gc::Params P{};
  struct Cell {
    std::vector<gc::KP> (*fn)();
    bool (*owner)(const std::vector<gc::KP>&, const gc::PoseCtx&, const gc::Params&);
  };
  const Cell table[] = {
    {fx::orbit_up,    gc::is_orbit_up},
    {fx::orbit_down,  gc::is_orbit_down},
    {fx::orbit_left,  gc::is_orbit_left},
    {fx::orbit_right, gc::is_orbit_right},
  };
  const auto rules = std::vector{gc::is_orbit_up, gc::is_orbit_down,
                                  gc::is_orbit_left, gc::is_orbit_right};
  for (const auto& c : table) {
    auto kpts = c.fn();
    auto ctx  = gc::build_ctx(kpts, P.conf_threshold);
    int fires = 0;
    for (auto r : rules) {
      if (r(kpts, *ctx, P)) ++fires;
    }
    EXPECT_EQ(fires, 1);
    EXPECT_TRUE(c.owner(kpts, *ctx, P));
  }
}

TEST(Rules, OrbitBlockedWhenOtherArmRaised) {
  const gc::Params P{};
  auto kpts = fx::orbit_right();
  // Lift the image-RIGHT wrist to shoulder height -> two-handed.
  kpts[gc::RIGHT_WRIST] = {450, 200, 0.9};
  auto ctx = gc::build_ctx(kpts, P.conf_threshold);
  ASSERT_TRUE(ctx.has_value());
  EXPECT_FALSE(gc::is_orbit_right(kpts, *ctx, P));
}

TEST(Rules, OrbitRightShadowsYawLeftPriority) {
  const auto& rules = gc::RULES();
  auto idx_of = [&](uint8_t gid) -> int {
    for (size_t i = 0; i < rules.size(); ++i) {
      if (rules[i].first == gid) return static_cast<int>(i);
    }
    return -1;
  };
  EXPECT_LT(idx_of(gc::O_RIGHT_FOREARM_OUT), idx_of(gc::O_LEFT_ARM_EXTENDED));
}

TEST(Rules, PriorityLandOverUnlock) {
  const gc::Params P{};
  auto kpts = fx::land();
  auto ctx  = gc::build_ctx(kpts, P.conf_threshold);
  EXPECT_EQ(gc::classify(kpts, ctx, P), gc::O_ARMS_CROSSED_CHEST);
}

TEST(Rules, BackwardDisabledByDefault) {
  const gc::Params P{};
  auto kpts = fx::neutral();
  auto ctx  = gc::build_ctx(kpts, P.conf_threshold);
  EXPECT_FALSE(gc::is_backward(kpts, *ctx, P));
}

TEST(Rules, BackwardCanBeEnabled) {
  gc::Params P{};
  P.enable_backward = true;
  auto kpts = fx::neutral();
  kpts[gc::LEFT_WRIST]  = {310, 450, 0.9};
  kpts[gc::RIGHT_WRIST] = {390, 450, 0.9};
  auto ctx = gc::build_ctx(kpts, P.conf_threshold);
  EXPECT_TRUE(gc::is_backward(kpts, *ctx, P));
}

TEST(Rules, EnabledSetSkipsDisabled) {
  const gc::Params P{};
  auto kpts = fx::hover();
  auto ctx  = gc::build_ctx(kpts, P.conf_threshold);
  std::set<uint8_t> enabled = {gc::O_RIGHT_ARM_RAISED, gc::O_RIGHT_ARM_LOWERED};
  EXPECT_EQ(gc::classify(kpts, ctx, P, &enabled), gc::O_NONE);
}

// HandKeypoints2D.keypoints is variable-length now — build_hand_ctx must fail closed
// (nullopt) on a short hand instead of indexing 0..20 OOB.
TEST(HandGuard, ShortHandReturnsNulloptFailClosed) {
  for (std::size_t n : {std::size_t{0}, std::size_t{5}, std::size_t{20}}) {
    std::vector<gc::KP> kps(n);
    EXPECT_FALSE(gc::build_hand_ctx(kps).has_value()) << "n=" << n << " must be nullopt (OOB guard)";
  }
  std::vector<gc::KP> full(21);          // exactly 21 → ctx builds (value present)
  EXPECT_TRUE(gc::build_hand_ctx(full).has_value());
}

TEST(HandShape, ClassifiesSupportedShapes) {
  auto fist = neutral_hand();
  EXPECT_EQ(gc::classify_hand_shape(fist), "fist");

  auto point = neutral_hand();
  point[gc::H_INDEX_TIP] = {0, 20};
  EXPECT_EQ(gc::classify_hand_shape(point), "point");

  auto thumb = neutral_hand();
  thumb[gc::H_THUMB_TIP] = {10, -12};
  EXPECT_EQ(gc::classify_hand_shape(thumb), "thumbs_up");

  auto pinch = neutral_hand();
  pinch[gc::H_THUMB_TIP] = {20, 20};
  pinch[gc::H_INDEX_TIP] = {20, 20};
  EXPECT_EQ(gc::classify_hand_shape(pinch), "pinch");

  auto palm = neutral_hand();
  palm[gc::H_THUMB_TIP] = {20, 0};
  palm[gc::H_INDEX_TIP] = {0, 20};
  palm[gc::H_MIDDLE_TIP] = {0, 25};
  palm[gc::H_RING_TIP] = {-20, 20};
  palm[gc::H_PINKY_TIP] = {-25, 10};
  EXPECT_EQ(gc::classify_hand_shape(palm), "open_palm");
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
