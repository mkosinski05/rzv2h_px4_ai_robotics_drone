// Hand-attitude controller state machine (D5). Pure logic, no ROS / no time-source deps:
// the node feeds it per-tick boolean inputs + dt, and applies the returned decisions to its
// publishers, thrust ramp, SHM, and disarm path. Keeping it pure makes D5 (including the
// HARD_FAIL disarm retry/timeout path and the att-stale priority branch) unit-testable.
//
// States:
//   PREFLIGHT_FAILED — result-file missing/stale/wrong/parse-fail → publish NOTHING.
//   HARD_FAIL        — runtime graph guard saw a foreign OCM/setpoint publisher (latched);
//                      explicit DISARM via vehicle_command, retry/wait, shutdown only once
//                      disarmed. Never leaves.
//   DISABLED         — not (flight_ok && enable_on): thrust 0; hold offboard with a level
//                      setpoint when attitude is fresh, else heartbeat-only.
//   IDLE             — flight_ok && enable_on, waiting for the engage gesture; level + thrust 0.
//   ENGAGED          — mirror filtered hand roll into q_d; thrust ramps to cmd.
//   HOLD             — fist (intentional) or lost (hand/quality lost): level; fist holds a
//                      reduced thrust, lost ramps thrust to 0.
//
// The att-stale priority branch and the graph guard are evaluated BEFORE the normal state
// switch (D5 §"PRIORITY BRANCH = EARLY-RETURN"): a tick in those conditions emits no
// attitude setpoint regardless of the underlying state.
#pragma once

#include <cstdint>

namespace hand_attitude_controller {

enum class State : uint8_t {
  PREFLIGHT_FAILED = 0,
  HARD_FAIL,
  DISABLED,
  IDLE,
  ENGAGED,
  HOLD,
};

enum class HoldReason : uint8_t { none = 0, fist, lost };

inline const char* state_name(State s) {
  switch (s) {
    case State::PREFLIGHT_FAILED: return "PREFLIGHT_FAILED";
    case State::HARD_FAIL:        return "HARD_FAIL";
    case State::DISABLED:         return "DISABLED";
    case State::IDLE:             return "IDLE";
    case State::ENGAGED:          return "ENGAGED";
    case State::HOLD:             return "HOLD";
  }
  return "?";
}

struct FsmConfig {
  double debounce_s{0.30};          // open-palm stable hold before engage
  double recapture_s{1.0};          // lost longer than this → force neutral re-capture
  double att_stale_grace_s{0.30};   // keep heartbeat this long after att goes stale, then stop
  double disarm_wait_s{1.0};        // wait for disarm to take effect before retrying
  int    disarm_retry_max{3};
  double thrust_cmd{0.30};          // ENGAGED thrust target (normalised)
  double hold_factor{0.0};          // HOLD(fist) thrust = thrust_cmd * hold_factor
  // HOLD(lost) thrust = thrust_cmd * lost_hold_factor. Default 0.0 = motors at idle MINIMUM the
  // instant the hand lock is lost (no hover-hold delay): the drone stays armed + OFFBOARD (level,
  // heartbeat kept; land-disarm off via COM_DISARM_LAND<=0) and waits for the agent to re-lock the
  // best hand — control resumes as soon as a hand reappears. Only an RC disarm / kill / flight-mode
  // change (→ !flight_ok) leaves HOLD. Set to 1.0 to keep hover thrust on lost instead. Attitude
  // stays level either way. The attitude-stale safety branch still forces thrust 0 and drops OFFBOARD.
  double lost_hold_factor{0.0};
};

// Per-tick inputs. The node computes every flag from receipt-time-local freshness, the SHM
// drain, the RC gate, and the live graph poll (see hand_attitude_node.cpp).
struct FsmInputs {
  double dt{0.0};

  bool preflight_ok{false};       // result-file admitted at startup (latched true by node)
  bool graph_violation{false};    // foreign OCM/setpoint publisher seen (post graph-settle)

  // Attitude freshness, 3-case (D4):
  bool att_ever_fresh{false};     // vehicle_attitude received at least one fresh sample
  bool att_fresh{false};          // fresh right now
  bool att_stale_after_valid{false};  // was valid, now stale

  bool flight_ok{false};          // status+control_mode fresh && armed && offboard && att_fresh
  bool enable_on{false};          // RC gate (aux1 hysteresis or offboard-implicit)
  bool last_known_armed_or_offboard{false};  // for att-stale branch + HARD_FAIL disarm decision

  // Hand / gesture (all false when no valid hand this tick):
  bool hand_ok{false};            // drained + epoch-clean + age in [0,STALE] + roll valid
  bool is_open_palm{false};
  bool upright{false};            // hand pointing up (near-neutral roll band)
  bool stable{false};             // roll stddev < threshold over the stable window
  bool is_fist{false};
  bool wrist_below{false};        // hand lowered out of the engage zone

  // HARD_FAIL disarm feedback:
  bool disarmed{false};           // vehicle_status.arming_state == DISARMED (fresh)
  bool disarm_denied{false};      // ACK DENIED/REJECTED/FAILED for our disarm cmd this tick
};

struct FsmOutput {
  State state{State::PREFLIGHT_FAILED};

  bool   emit_ocm{false};         // publish offboard_control_mode heartbeat this tick
  bool   emit_asp{false};         // publish vehicle_attitude_setpoint this tick
  bool   use_hand_roll{false};    // asp roll = filtered hand roll (ENGAGED); else level (0)
  double thrust_target{0.0};      // node ramps thrust_now toward this…
  bool   thrust_immediate_zero{false};  // …unless set: thrust_now = 0 NOW, bypass ramp

  bool   capture_neutral{false};  // capture theta_neutral this tick (engage from IDLE / recapture)
  bool   reset_roll_filter{false};// zero roll_f + EMA state

  bool   request_disarm{false};   // publish a vehicle_command DISARM this tick (HARD_FAIL)
  bool   request_shutdown{false}; // safe to shut the node down (HARD_FAIL, once disarmed)
};

class HandAttitudeFsm {
 public:
  explicit HandAttitudeFsm(const FsmConfig& cfg) : cfg_(cfg) {}

  State state() const { return state_; }
  HoldReason hold_reason() const { return hold_reason_; }

  FsmOutput step(const FsmInputs& in) {
    FsmOutput out;

    // ── PREFLIGHT_FAILED: publish nothing until the node latches preflight_ok. ──
    if (state_ == State::PREFLIGHT_FAILED) {
      if (in.preflight_ok) {
        transition(State::DISABLED);
      } else {
        return finish(out);  // NOTHING
      }
    }

    // ── HARD_FAIL: latched; only the disarm path runs. ──
    if (state_ == State::HARD_FAIL) {
      return finish(handle_hard_fail(in, out));
    }

    // ── Runtime graph guard: foreign publisher → latch HARD_FAIL (D5/D7). ──
    if (in.graph_violation) {
      enter_hard_fail(in);
      return finish(handle_hard_fail(in, out));
    }

    // ── Priority att-stale branch (D5 early-return, before any state publish). ──
    // Was-valid-then-stale while armed/offboard: thrust 0, NO asp, keep heartbeat only
    // until the grace elapses, then stop heartbeat → PX4 offboard-loss → Disarm.
    if (in.att_stale_after_valid && in.last_known_armed_or_offboard) {
      att_stale_timer_ += in.dt;
      out.emit_asp = false;
      out.thrust_immediate_zero = true;
      out.emit_ocm = (att_stale_timer_ <= cfg_.att_stale_grace_s);
      return finish(out);
    }
    att_stale_timer_ = 0.0;

    switch (state_) {
      case State::DISABLED: step_disabled(in, out); break;
      case State::IDLE:     step_idle(in, out);     break;
      case State::ENGAGED:  step_engaged(in, out);  break;
      case State::HOLD:     step_hold(in, out);     break;
      default: break;  // PREFLIGHT_FAILED/HARD_FAIL handled above
    }
    return finish(out);
  }

 private:
  void transition(State next) {
    if (next != state_) {
      state_ = next;
      // Reset per-state accumulators on entry.
      engage_hold_timer_ = 0.0;
      lost_timer_ = 0.0;
    }
  }

  void enter_hard_fail(const FsmInputs& in) {
    state_ = State::HARD_FAIL;
    hard_fail_needs_disarm_ = in.last_known_armed_or_offboard;
    disarm_attempts_ = 0;
    disarm_wait_timer_ = cfg_.disarm_wait_s;  // allow an immediate first attempt
  }

  FsmOutput& handle_hard_fail(const FsmInputs& in, FsmOutput& out) {
    // Never publish OCM/ASP in HARD_FAIL: a foreign publisher already holds offboard, so
    // staying silent is not enough — we must actively disarm (Phase 1 props-off).
    out.emit_ocm = false;
    out.emit_asp = false;
    out.thrust_immediate_zero = true;

    if (!hard_fail_needs_disarm_) {
      out.request_shutdown = true;  // nothing armed/offboard at entry → safe to exit
      return out;
    }
    if (in.disarmed) {
      out.request_shutdown = true;  // confirmed disarmed → exit
      return out;
    }

    // A denial means the last attempt failed — let the next eligible tick retry now.
    if (in.disarm_denied) disarm_wait_timer_ = cfg_.disarm_wait_s;

    disarm_wait_timer_ += in.dt;
    if (disarm_wait_timer_ >= cfg_.disarm_wait_s) {
      if (disarm_attempts_ < cfg_.disarm_retry_max) {
        out.request_disarm = true;
        ++disarm_attempts_;
        disarm_wait_timer_ = 0.0;
      }
      // else: retries exhausted → hold HARD_FAIL silent; node warns operator / RC-kill.
    }
    return out;
  }

  void step_disabled(const FsmInputs& in, FsmOutput& out) {
    out.thrust_immediate_zero = true;
    out.thrust_target = 0.0;
    if (in.att_fresh) {
      // Hold offboard with a level setpoint so a later OFFBOARD switch is accepted.
      out.emit_ocm = true;
      out.emit_asp = true;
      out.use_hand_roll = false;
    } else {
      // Never (yet) fresh attitude: no yaw_safe → can't build a safe q_d. Heartbeat only.
      out.emit_ocm = true;
      out.emit_asp = false;
    }
    if (in.flight_ok && in.enable_on) {
      transition(State::IDLE);
      out.reset_roll_filter = true;
    }
  }

  void step_idle(const FsmInputs& in, FsmOutput& out) {
    // flight_ok implies att_fresh, so a level setpoint is always safe here.
    out.emit_ocm = true;
    out.emit_asp = true;
    out.use_hand_roll = false;
    out.thrust_immediate_zero = true;
    out.thrust_target = 0.0;

    if (!in.flight_ok || !in.enable_on) {
      transition(State::DISABLED);
      return;
    }

    const bool engage_pose =
        in.hand_ok && in.is_open_palm && in.upright && in.stable;
    if (engage_pose) {
      engage_hold_timer_ += in.dt;
    } else {
      engage_hold_timer_ = 0.0;
    }
    if (engage_hold_timer_ >= cfg_.debounce_s) {
      out.capture_neutral = true;
      out.reset_roll_filter = true;
      transition(State::ENGAGED);
    }
  }

  void step_engaged(const FsmInputs& in, FsmOutput& out) {
    out.emit_ocm = true;

    if (!in.flight_ok || !in.enable_on) {
      // Lost OFFBOARD/armed or RC enable: thrust 0 immediately, drop to DISABLED.
      transition(State::DISABLED);
      out.emit_asp = true;          // keep holding offboard with a level setpoint
      out.use_hand_roll = false;
      out.thrust_immediate_zero = true;
      out.thrust_target = 0.0;
      return;
    }
    if (in.is_fist) {
      enter_hold(HoldReason::fist);
      out.emit_asp = true; out.use_hand_roll = false;
      out.thrust_target = cfg_.thrust_cmd * cfg_.hold_factor;
      return;
    }
    if (!in.hand_ok || in.wrist_below) {
      // Hand lock lost: HOLD level, but keep hover thrust (lost_hold_factor) so the
      // props keep spinning and the drone holds instead of dropping — wait for re-lock.
      enter_hold(HoldReason::lost);
      out.emit_asp = true; out.use_hand_roll = false;
      out.thrust_target = cfg_.thrust_cmd * cfg_.lost_hold_factor;
      return;
    }

    // Normal mirror tick: q_d from filtered hand roll, thrust ramps to cmd.
    out.emit_asp = true;
    out.use_hand_roll = true;
    out.thrust_target = cfg_.thrust_cmd;
  }

  void step_hold(const FsmInputs& in, FsmOutput& out) {
    out.emit_ocm = true;
    out.emit_asp = true;
    out.use_hand_roll = false;  // level

    if (!in.flight_ok || !in.enable_on) {
      transition(State::DISABLED);
      out.thrust_immediate_zero = true;
      out.thrust_target = 0.0;
      return;
    }

    if (hold_reason_ == HoldReason::lost) {
      // lost → HOLD level at thrust_cmd*lost_hold_factor (default 0 = idle minimum), motors keep
      // spinning, drone stays armed + OFFBOARD, waiting for the agent to re-lock the best hand.
      out.thrust_target = cfg_.thrust_cmd * cfg_.lost_hold_factor;
      lost_timer_ += in.dt;
      if (lost_timer_ >= cfg_.recapture_s) need_recapture_ = true;
    } else {
      out.thrust_target = cfg_.thrust_cmd * cfg_.hold_factor;  // fist → reduced hold thrust
    }

    // Re-engage when the open-palm pose is stable again.
    const bool engage_pose =
        in.hand_ok && in.is_open_palm && in.upright && in.stable && !in.is_fist;
    if (engage_pose) {
      engage_hold_timer_ += in.dt;
    } else {
      engage_hold_timer_ = 0.0;
    }
    if (engage_hold_timer_ >= cfg_.debounce_s) {
      // Keep the captured neutral on a fist-hold; re-capture only if the hand was lost long.
      const bool recapture = (hold_reason_ == HoldReason::lost) && need_recapture_;
      if (recapture) {
        out.capture_neutral = true;
        out.reset_roll_filter = true;
      }
      need_recapture_ = false;
      transition(State::ENGAGED);
    }
  }

  void enter_hold(HoldReason r) {
    hold_reason_ = r;
    state_ = State::HOLD;
    engage_hold_timer_ = 0.0;
    lost_timer_ = 0.0;
    if (r != HoldReason::lost) need_recapture_ = false;
  }

  FsmOutput& finish(FsmOutput& out) {
    out.state = state_;
    return out;
  }

  FsmConfig cfg_;
  State state_{State::PREFLIGHT_FAILED};
  HoldReason hold_reason_{HoldReason::none};

  // Timers (seconds, advanced by dt):
  double engage_hold_timer_{0.0};
  double lost_timer_{0.0};
  double att_stale_timer_{0.0};
  bool   need_recapture_{false};

  // HARD_FAIL disarm bookkeeping:
  bool   hard_fail_needs_disarm_{false};
  int    disarm_attempts_{0};
  double disarm_wait_timer_{0.0};
};

}  // namespace hand_attitude_controller
