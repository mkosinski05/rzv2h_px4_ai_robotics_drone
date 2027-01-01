// HARD_FAIL path (D5/D7/D8): graph violation → latch HARD_FAIL → explicit DISARM with
// retry/timeout → shutdown only once disarmed.
#include <gtest/gtest.h>

#include "hand_attitude_controller/state_machine.hpp"

namespace hac = hand_attitude_controller;

namespace {
constexpr double kDt = 0.02;

hac::FsmConfig cfg() {
  hac::FsmConfig c;
  c.disarm_wait_s = 0.1;     // ≈ 5 ticks, but a denial resets the timer for an immediate retry
  c.disarm_retry_max = 3;
  return c;
}

hac::FsmInputs base() {
  hac::FsmInputs in;
  in.dt = kDt;
  in.preflight_ok = true;
  in.att_ever_fresh = true;
  in.att_fresh = true;
  return in;
}
}  // namespace

TEST(HardFail, GraphViolationWhileArmedDisarmsThenShutsDown) {
  hac::HandAttitudeFsm fsm(cfg());

  // Latch HARD_FAIL: foreign publisher seen while armed/offboard.
  hac::FsmInputs v = base();
  v.graph_violation = true;
  v.last_known_armed_or_offboard = true;
  auto out = fsm.step(v);
  EXPECT_EQ(out.state, hac::State::HARD_FAIL);
  EXPECT_FALSE(out.emit_ocm);
  EXPECT_FALSE(out.emit_asp);
  EXPECT_TRUE(out.thrust_immediate_zero);
  EXPECT_TRUE(out.request_disarm);          // attempt 1
  EXPECT_FALSE(out.request_shutdown);

  // Each denial forces another attempt, up to retry_max.
  hac::FsmInputs denied = base();
  denied.disarm_denied = true;
  int disarms = 1;
  for (int i = 0; i < 2; ++i) {
    out = fsm.step(denied);
    if (out.request_disarm) ++disarms;
  }
  EXPECT_EQ(disarms, 3);                     // attempts 2 and 3

  // Retries exhausted: no more disarm commands, still HARD_FAIL, no shutdown.
  out = fsm.step(denied);
  EXPECT_FALSE(out.request_disarm);
  EXPECT_EQ(out.state, hac::State::HARD_FAIL);
  EXPECT_FALSE(out.request_shutdown);

  // Vehicle reports DISARMED → safe to shut down.
  hac::FsmInputs disarmed = base();
  disarmed.disarmed = true;
  out = fsm.step(disarmed);
  EXPECT_TRUE(out.request_shutdown);
}

TEST(HardFail, GraphViolationWhileIdleShutsDownNoDisarm) {
  hac::HandAttitudeFsm fsm(cfg());
  hac::FsmInputs v = base();
  v.graph_violation = true;
  v.last_known_armed_or_offboard = false;   // nothing armed/offboard → nothing to disarm
  const auto out = fsm.step(v);
  EXPECT_EQ(out.state, hac::State::HARD_FAIL);
  EXPECT_FALSE(out.request_disarm);
  EXPECT_TRUE(out.request_shutdown);
}

TEST(HardFail, LatchedAcrossClearedViolation) {
  hac::HandAttitudeFsm fsm(cfg());
  hac::FsmInputs v = base();
  v.graph_violation = true;
  v.last_known_armed_or_offboard = true;
  fsm.step(v);
  ASSERT_EQ(fsm.state(), hac::State::HARD_FAIL);

  // Even if the foreign publisher vanishes, HARD_FAIL is latched — never returns to flying.
  hac::FsmInputs cleared = base();
  cleared.graph_violation = false;
  cleared.flight_ok = true;
  cleared.enable_on = true;
  const auto out = fsm.step(cleared);
  EXPECT_EQ(out.state, hac::State::HARD_FAIL);
  EXPECT_FALSE(out.emit_ocm);
  EXPECT_FALSE(out.emit_asp);
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
