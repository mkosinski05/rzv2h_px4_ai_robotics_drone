// hand_attitude_controller node (PR1, Phase 1 props-off).
//
// Consumes the agent's /rzv2h_hand SHM ring, extracts a roll-only hand orientation, and
// publishes an OFFBOARD attitude setpoint (q_d) + heartbeat at tick_hz, driven by the pure
// HandAttitudeFsm (state_machine.hpp). It does NOT arm or switch mode — the pilot arms +
// selects OFFBOARD on the RC; the node only mirrors hand roll once flight_ok && enable_on.
//
// Safety spine (see plan D5/D7/D10):
//   • PREFLIGHT_FAILED until the CA55-local result-file is admitted (startup, latched).
//   • Runtime graph guard: a foreign OCM/setpoint publisher latches HARD_FAIL + explicit
//     DISARM via /fmu/in/vehicle_command, retried until vehicle_status reports DISARMED.
//   • Freshness uses RECEIPT-TIME local (std::chrono::system_clock), never PX4 msg.timestamp
//     (PX4 stamps time-since-boot — a different epoch).
#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <deque>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <px4_msgs/msg/manual_control_setpoint.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/vehicle_attitude_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_command_ack.hpp>
#include <px4_msgs/msg/vehicle_control_mode.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

#include <std_msgs/msg/bool.hpp>

#include <rzv2h_shm/pose_shm.hpp>

#include "hand_attitude_controller/attitude_math.hpp"
#include "hand_attitude_controller/hand_orientation.hpp"
#include "hand_attitude_controller/preflight_gate.hpp"
#include "hand_attitude_controller/state_machine.hpp"

namespace hand_attitude_controller {

class HandAttitudeNode : public rclcpp::Node {
 public:
  HandAttitudeNode();
  ~HandAttitudeNode() override;

 private:
  using SteadyMs = std::chrono::milliseconds;
  using SysClock = std::chrono::system_clock;

  // ── Parameters ──────────────────────────────────────────────────────────
  void declare_parameters();
  void load_parameters();

  // ── Preflight gate (D10) ────────────────────────────────────────────────
  // Reads the CA55-local result-file once; latches preflight_ok_ on success.
  bool admit_preflight();
  bool check_result_file_perms(const std::string& path) const;

  // ── SHM (D5 drain + epoch-clean) ────────────────────────────────────────
  void init_shm();
  void schedule_shm_retry();
  // Drains the ring to the latest epoch-clean frame; sets have_hand_ / latest_hand_.
  void drain_hand_shm();

  // ── Subscriptions ───────────────────────────────────────────────────────
  void on_status(px4_msgs::msg::VehicleStatus::SharedPtr msg);
  void on_control_mode(px4_msgs::msg::VehicleControlMode::SharedPtr msg);
  void on_attitude(px4_msgs::msg::VehicleAttitude::SharedPtr msg);
  void on_manual_control(px4_msgs::msg::ManualControlSetpoint::SharedPtr msg);
  void on_command_ack(px4_msgs::msg::VehicleCommandAck::SharedPtr msg);

  // ── Tick ────────────────────────────────────────────────────────────────
  void on_tick();
  FsmInputs build_inputs(double dt);
  bool graph_violation();           // poll count_publishers after settle
  bool compute_enable_on();         // RC gate (aux1 / offboard_implicit), fail-closed
  // Optional additive engage gate (B5-3): when engage_permit_required_, ENGAGED also needs a fresh
  // permit=true (the agent's demo_mode==hand_tilt, republished by qgc_track_bridge). It never
  // bypasses compute_enable_on()/flight_ok/preflight/graph-guard — it only adds a requirement.
  bool engage_permit_ok() const;
  // Fills hand_ok_/is_open_palm_/upright_/stable_/is_fist_/wrist_below_ + roll bookkeeping.
  void process_hand();

  // ── Publishers ──────────────────────────────────────────────────────────
  void publish_ocm();
  void publish_asp(bool use_hand_roll, double thrust_now);
  void publish_disarm();
  void publish_bench_permit();      // MAV_CMD_USER_1 force_offboard permit heartbeat to PX4

  // Helpers
  uint64_t now_us_sys() const;      // system_clock µs (matches agent capture_ts_us epoch)
  uint64_t px4_stamp_us() const;    // outbound msg.timestamp (node now(), like px4_follower)
  bool fresh(const SysClock::time_point& rx, double max_ms) const;

  // ── ROS entities ─────────────────────────────────────────────────────────
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr        sub_status_;
  rclcpp::Subscription<px4_msgs::msg::VehicleControlMode>::SharedPtr   sub_control_mode_;
  rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr      sub_attitude_;
  rclcpp::Subscription<px4_msgs::msg::ManualControlSetpoint>::SharedPtr sub_manual_;
  rclcpp::Subscription<px4_msgs::msg::VehicleCommandAck>::SharedPtr    sub_cmd_ack_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr                 sub_engage_permit_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr                 sub_force_offboard_;

  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr     pub_ocm_;
  rclcpp::Publisher<px4_msgs::msg::VehicleAttitudeSetpoint>::SharedPtr pub_asp_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr          pub_cmd_;

  rclcpp::TimerBase::SharedPtr tick_timer_;
  rclcpp::TimerBase::SharedPtr shm_retry_timer_;

  // ── Latest /fmu/out state + receipt times ────────────────────────────────
  std::array<float, 4> att_q_{{1.f, 0.f, 0.f, 0.f}};
  bool   att_ever_fresh_{false};
  SysClock::time_point status_rx_{}, control_mode_rx_{}, att_rx_{}, manual_rx_{};
  bool   have_status_{false}, have_control_mode_{false}, have_manual_{false};
  uint8_t arming_state_{0};
  uint8_t nav_state_{255};
  bool   offboard_enabled_{false};
  // manual_control_setpoint
  bool    mcs_valid_{false};
  uint8_t mcs_source_{0};
  float   mcs_aux1_{0.f};
  // disarm ack feedback (consumed once per tick)
  bool   pending_disarm_denied_{false};
  // engage permit (B5-3) — additive opt-in gate; fail-closed when stale/absent
  bool   engage_permit_required_{false};
  double engage_permit_fresh_ms_{1500.0};
  bool   have_permit_{false};
  bool   permit_value_{false};
  SysClock::time_point permit_rx_{};
  // bench-arm permit (custom-QGC force_offboard, fail-closed). Forwarded to PX4 as a MAV_CMD_USER_1
  // heartbeat while live; withdrawal-while-armed disarms (heartbeat-loss safety). fo_ever_true_
  // latch scopes that disarm to vehicles that actually entered the force_offboard regime.
  bool   have_fo_{false};
  bool   fo_value_{false};
  bool   fo_ever_true_{false};
  double fo_fresh_ms_{1500.0};
  int    fo_tick_div_{0};            // tick decimator → ~2 Hz permit heartbeat / disarm retry
  SysClock::time_point fo_rx_{};

  // ── SHM ──────────────────────────────────────────────────────────────────
  rzv2h_shm::ShmHandQueue* hand_q_{nullptr};
  uint32_t hand_epoch_{0};
  int      shm_retries_{0};
  bool     have_hand_{false};                 // a clean frame was drained this tick
  rzv2h_shm::ShmHandFrame latest_hand_{};
  int64_t  hand_rx_us_{0};                     // local now_us_sys() when the last NEW frame was
                                               // drained; the stale gate keys on THIS, not the
                                               // payload capture_ts (immune to a frozen/buggy
                                               // producer that keeps writing a fresh timestamp)

  // ── Roll bookkeeping ──────────────────────────────────────────────────────
  double roll_f_{0.0};            // filtered roll command [rad] (after EMA→deadband→clamp→rate-limit)
  double ema_state_{0.0};         // EMA accumulator feeding roll_f_
  double theta_neutral_{0.0};     // captured neutral (theta_signed) [rad]
  bool   have_neutral_{false};
  double last_theta_signed_{0.0}; // this tick's mirror-applied camera roll angle
  bool   last_theta_valid_{false};
  std::deque<double>  theta_window_;  // recent theta_signed for stddev / stable gate
  std::deque<int64_t> theta_t_us_;    // matching capture timestamps → gap-tolerant time window
  uint32_t hand_valid_count_{0};      // valid-hand ticks since last rate log (diagnostics)
  uint32_t tick_total_count_{0};      // total ticks since last rate log
  // per-tick hand decisions (filled by process_hand)
  bool   hand_ok_{false}, is_open_palm_{false}, upright_{false}, stable_{false};
  bool   is_fist_{false}, wrist_below_{false};

  // ── Thrust ramp ────────────────────────────────────────────────────────────
  double thrust_now_{0.0};

  // ── Timing ─────────────────────────────────────────────────────────────────
  rclcpp::Time last_tick_{};
  rclcpp::Time last_rate_log_{};  // last valid-hand rate diagnostic emission
  SysClock::time_point start_time_{};
  bool preflight_ok_{false};

  // ── Config ─────────────────────────────────────────────────────────────────
  std::string shm_name_;
  double tick_hz_{50.0};
  double stale_ms_{150.0};
  RollQualityCfg quality_{};
  // neutral / engage-zone
  int    stable_window_frames_{10};   // legacy (kept for yaml compat; superseded by ms+min_samples)
  double stable_window_ms_{400.0};    // gap-tolerant stability window span
  int    stable_min_samples_{4};      // min valid samples within the span (tolerates dropouts)
  double stable_roll_stddev_deg_{4.0};
  double debounce_ms_{300.0};
  double upright_max_deg_{20.0};
  double wrist_below_norm_{0.80};
  // roll
  double roll_sign_{1.0};
  bool   camera_mirror_x_{true};
  double deadband_deg_{3.0};
  double max_tilt_deg_{15.0};
  double rate_limit_dps_{30.0};
  double ema_alpha_{0.3};
  // rc gate
  std::string rc_mode_{"offboard_implicit"};
  double aux_on_{0.6}, aux_off_{0.4}, rx_fresh_ms_{200.0};
  bool   aux_latch_{false};
  // freshness
  double att_fresh_ms_{100.0}, status_fresh_ms_{1000.0}, control_mode_fresh_ms_{1000.0};
  double att_stale_grace_ms_{300.0};
  // thrust
  bool   motor_test_enabled_{true};
  double thrust_cmd_{0.30}, thrust_ramp_s_{2.0}, hold_factor_{0.0};
  double lost_hold_factor_{0.0};        // HOLD(lost) thrust = thrust_cmd * this (0 = idle min; 1.0 = hover)
  bool   disarm_on_lock_loss_{false};   // false: lock loss → HOLD (motors min), do NOT disarm (headball/flight demo)
  // yaw-follow (active-track-style): while ENGAGED, yaw the drone to keep the locked hand centred
  // horizontally in-frame. Visual servo — closes through the drone camera (err→0 as it yaws).
  bool   yaw_follow_enabled_{true};
  double yaw_follow_kp_{1.2};           // rad/s per unit horizontal error (err ∈ [-0.5,0.5])
  double yaw_follow_deadband_{0.04};    // |err| below this → no yaw (centre dead-zone)
  double yaw_follow_rate_max_{0.5};     // rad/s clamp
  double yaw_follow_sign_{1.0};         // flip to -1.0 if it yaws the wrong way (camera mount/mirror)
  double hand_cx_norm_{0.5};            // latest hand horizontal centre, normalized [0,1] (0.5=centred)
  bool   hand_cx_valid_{false};
  double yaw_target_{0.0};              // integrated commanded heading (rad) while following
  bool   yaw_captured_{false};          // yaw_target_ seeded from measured yaw on (re)engage
  // px4 params expected (re-checked by preflight gate)
  double exp_com_of_loss_t_{0.5};
  int    exp_com_obl_rc_act_{7};
  int    exp_rc_map_aux1_{9};
  // preflight
  std::string preflight_result_file_;
  double preflight_max_age_s_{30.0};
  double recapture_ms_{1000.0};
  // graph guard
  double graph_period_ms_{20.0}, graph_settle_ms_{2000.0};
  double disarm_wait_ms_{1000.0};
  int    disarm_retry_max_{3};
  // mavlink ids
  int sys_src_{1}, comp_src_{191}, sys_tgt_{1}, comp_tgt_{1};

  std::unique_ptr<HandAttitudeFsm> fsm_;
};

}  // namespace hand_attitude_controller
