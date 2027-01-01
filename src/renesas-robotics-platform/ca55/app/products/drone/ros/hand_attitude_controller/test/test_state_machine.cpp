// Pure FSM transitions (D5): PREFLIGHT_FAILED → DISABLED → IDLE → ENGAGED → HOLD, plus the
// att-stale priority branch and the publish invariants.
#include <gtest/gtest.h>

#include "hand_attitude_controller/state_machine.hpp"

namespace hac = hand_attitude_controller;

namespace {
constexpr double kDt = 0.02;  // 50 Hz

hac::FsmConfig cfg() {
  hac::FsmConfig c;
  c.debounce_s = 0.04;        // 2 ticks
  c.recapture_s = 0.04;
  c.att_stale_grace_s = 0.04;
  c.disarm_wait_s = 0.1;
  c.disarm_retry_max = 3;
  c.thrust_cmd = 0.30;
  c.hold_factor = 0.0;
  c.lost_hold_factor = 1.0;   // HOLD(lost) keeps hover thrust (motors spinning), waits for re-lock
  return c;
}

// Baseline: preflight OK, flying (armed+offboard, all fresh), RC enable on, no hand.
hac::FsmInputs flying() {
  hac::FsmInputs in;
  in.dt = kDt;
  in.preflight_ok = true;
  in.att_ever_fresh = true;
  in.att_fresh = true;
  in.flight_ok = true;
  in.enable_on = true;
  in.last_known_armed_or_offboard = true;
  return in;
}

hac::FsmInputs engage_pose() {
  hac::FsmInputs in = flying();
  in.hand_ok = true;
  in.is_open_palm = true;
  in.upright = true;
  in.stable = true;
  return in;
}
}  // namespace

TEST(Fsm, PreflightFailedPublishesNothing) {
  hac::HandAttitudeFsm fsm(cfg());
  hac::FsmInputs in;
  in.dt = kDt;
  in.preflight_ok = false;
  const auto out = fsm.step(in);
  EXPECT_EQ(out.state, hac::State::PREFLIGHT_FAILED);
  EXPECT_FALSE(out.emit_ocm);
  EXPECT_FALSE(out.emit_asp);
}

TEST(Fsm, DisabledNeverFreshHeartbeatOnly) {
  hac::HandAttitudeFsm fsm(cfg());
  hac::FsmInputs in;
  in.dt = kDt;
  in.preflight_ok = true;  // → DISABLED
  // att never fresh:
  in.att_ever_fresh = false;
  in.att_fresh = false;
  const auto out = fsm.step(in);
  EXPECT_EQ(out.state, hac::State::DISABLED);
  EXPECT_TRUE(out.emit_ocm);
  EXPECT_FALSE(out.emit_asp);   // no yaw_safe yet → no q_d
}

TEST(Fsm, DisabledFreshHoldsLevel) {
  hac::HandAttitudeFsm fsm(cfg());
  hac::FsmInputs in;
  in.dt = kDt;
  in.preflight_ok = true;
  in.att_ever_fresh = true;
  in.att_fresh = true;     // fresh but not flying → DISABLED level
  const auto out = fsm.step(in);
  EXPECT_EQ(out.state, hac::State::DISABLED);
  EXPECT_TRUE(out.emit_ocm);
  EXPECT_TRUE(out.emit_asp);
  EXPECT_FALSE(out.use_hand_roll);
  EXPECT_TRUE(out.thrust_immediate_zero);
}

TEST(Fsm, EngageThenFistHold) {
  hac::HandAttitudeFsm fsm(cfg());
  // Prime to DISABLED then IDLE.
  fsm.step(flying());                  // → IDLE (transitions during this tick)
  ASSERT_EQ(fsm.state(), hac::State::IDLE);

  // Hold the engage pose for the debounce window.
  fsm.step(engage_pose());
  auto out = fsm.step(engage_pose());  // debounce (0.04s) satisfied → ENGAGED
  EXPECT_EQ(fsm.state(), hac::State::ENGAGED);
  EXPECT_TRUE(out.capture_neutral || fsm.state() == hac::State::ENGAGED);

  // Normal mirror tick.
  out = fsm.step(engage_pose());
  EXPECT_EQ(out.state, hac::State::ENGAGED);
  EXPECT_TRUE(out.emit_asp);
  EXPECT_TRUE(out.use_hand_roll);
  EXPECT_NEAR(out.thrust_target, 0.30, 1e-9);

  // Fist → HOLD(fist): level, thrust = cmd*hold_factor (0).
  hac::FsmInputs fist = flying();
  fist.hand_ok = false;       // a fist fails the open-palm roll gate → hand_ok false…
  fist.is_fist = true;        // …but is_fist is detected independently.
  out = fsm.step(fist);
  EXPECT_EQ(out.state, hac::State::HOLD);
  EXPECT_EQ(fsm.hold_reason(), hac::HoldReason::fist);
  EXPECT_FALSE(out.use_hand_roll);
  EXPECT_NEAR(out.thrust_target, 0.0, 1e-9);
}

TEST(Fsm, EngageThenLostHoldKeepsHoverThrust) {
  // Headball / flight demo: on lock loss the drone HOLDS level at hover thrust
  // (lost_hold_factor=1.0 → thrust_cmd), motors keep spinning, waiting for re-lock.
  hac::HandAttitudeFsm fsm(cfg());
  fsm.step(flying());
  fsm.step(engage_pose());
  fsm.step(engage_pose());
  ASSERT_EQ(fsm.state(), hac::State::ENGAGED);

  hac::FsmInputs lost = flying();      // hand_ok=false, no fist → HOLD(lost)
  const auto out = fsm.step(lost);
  EXPECT_EQ(out.state, hac::State::HOLD);
  EXPECT_EQ(fsm.hold_reason(), hac::HoldReason::lost);
  EXPECT_FALSE(out.use_hand_roll);             // level attitude
  EXPECT_TRUE(out.emit_ocm);                   // keep OFFBOARD heartbeat (no disarm)
  EXPECT_FALSE(out.request_disarm);
  EXPECT_NEAR(out.thrust_target, 0.30, 1e-9);  // hover thrust kept (cmd * lost_hold_factor)
}

TEST(Fsm, EngageThenLostFactorZeroRampsToZero) {
  // lost_hold_factor=0 restores the old bench behaviour: no thrust without a hand.
  hac::FsmConfig c = cfg();
  c.lost_hold_factor = 0.0;
  hac::HandAttitudeFsm fsm(c);
  fsm.step(flying());
  fsm.step(engage_pose());
  fsm.step(engage_pose());
  ASSERT_EQ(fsm.state(), hac::State::ENGAGED);

  hac::FsmInputs lost = flying();
  const auto out = fsm.step(lost);
  EXPECT_EQ(out.state, hac::State::HOLD);
  EXPECT_EQ(fsm.hold_reason(), hac::HoldReason::lost);
  EXPECT_NEAR(out.thrust_target, 0.0, 1e-9);
}

TEST(Fsm, EngagedLosesFlightOkImmediateZero) {
  hac::HandAttitudeFsm fsm(cfg());
  fsm.step(flying());
  fsm.step(engage_pose());
  fsm.step(engage_pose());
  ASSERT_EQ(fsm.state(), hac::State::ENGAGED);

  hac::FsmInputs drop = engage_pose();
  drop.flight_ok = false;              // lost OFFBOARD/armed
  const auto out = fsm.step(drop);
  EXPECT_EQ(out.state, hac::State::DISABLED);
  EXPECT_TRUE(out.thrust_immediate_zero);
  EXPECT_FALSE(out.use_hand_roll);
}

TEST(Fsm, AttStalePriorityBranch) {
  hac::HandAttitudeFsm fsm(cfg());
  fsm.step(flying());                  // IDLE
  fsm.step(engage_pose());
  fsm.step(engage_pose());             // ENGAGED

  hac::FsmInputs stale = engage_pose();
  stale.att_fresh = false;
  stale.att_stale_after_valid = true;  // was valid, now stale, still armed/offboard
  // Within grace: heartbeat kept, NO attitude setpoint, thrust forced 0.
  auto out = fsm.step(stale);
  EXPECT_FALSE(out.emit_asp);
  EXPECT_TRUE(out.thrust_immediate_zero);
  EXPECT_TRUE(out.emit_ocm);

  // After the grace window the heartbeat stops too → PX4 offboard-loss → Disarm.
  fsm.step(stale);
  out = fsm.step(stale);
  EXPECT_FALSE(out.emit_asp);
  EXPECT_FALSE(out.emit_ocm);
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
