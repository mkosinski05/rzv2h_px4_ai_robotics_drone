#include "hand_attitude_controller/hand_attitude_node.hpp"

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <numeric>

namespace hand_attitude_controller {

namespace {
constexpr double kDeg2Rad = M_PI / 180.0;
}  // namespace

HandAttitudeNode::HandAttitudeNode() : rclcpp::Node("hand_attitude_controller") {
  declare_parameters();
  load_parameters();

  FsmConfig fcfg;
  fcfg.debounce_s        = debounce_ms_ / 1000.0;
  fcfg.recapture_s       = recapture_ms_ / 1000.0;
  fcfg.att_stale_grace_s = att_stale_grace_ms_ / 1000.0;
  fcfg.disarm_wait_s     = disarm_wait_ms_ / 1000.0;
  fcfg.disarm_retry_max  = disarm_retry_max_;
  fcfg.thrust_cmd        = motor_test_enabled_ ? thrust_cmd_ : 0.0;
  fcfg.hold_factor       = hold_factor_;
  fcfg.lost_hold_factor  = lost_hold_factor_;
  fsm_ = std::make_unique<HandAttitudeFsm>(fcfg);

  start_time_ = SysClock::now();

  // Preflight admission (startup-only, latched). Failure leaves preflight_ok_=false →
  // the FSM stays in PREFLIGHT_FAILED and publishes nothing.
  preflight_ok_ = admit_preflight();
  if (!preflight_ok_) {
    RCLCPP_ERROR(get_logger(),
                 "PREFLIGHT_FAILED: result-file '%s' not admitted — node will publish NOTHING. "
                 "Run scripts/preflight_hand_attitude.py and relaunch.",
                 preflight_result_file_.c_str());
  } else {
    RCLCPP_INFO(get_logger(), "preflight admitted from '%s'", preflight_result_file_.c_str());
  }

  // QoS: /fmu/out/* — PX4 publishes RELIABLE, BEST_EFFORT subscribers are compatible and
  // we only ever want the latest. /fmu/in/* — match PX4's RELIABLE KEEP_LAST(10) inputs.
  rclcpp::QoS qos_out(rclcpp::KeepLast(1));
  qos_out.best_effort();
  rclcpp::QoS qos_in(rclcpp::KeepLast(10));  // RELIABLE (default)

  sub_status_ = create_subscription<px4_msgs::msg::VehicleStatus>(
      "/fmu/out/vehicle_status", qos_out,
      std::bind(&HandAttitudeNode::on_status, this, std::placeholders::_1));
  sub_control_mode_ = create_subscription<px4_msgs::msg::VehicleControlMode>(
      "/fmu/out/vehicle_control_mode", qos_out,
      std::bind(&HandAttitudeNode::on_control_mode, this, std::placeholders::_1));
  sub_attitude_ = create_subscription<px4_msgs::msg::VehicleAttitude>(
      "/fmu/out/vehicle_attitude", qos_out,
      std::bind(&HandAttitudeNode::on_attitude, this, std::placeholders::_1));
  sub_manual_ = create_subscription<px4_msgs::msg::ManualControlSetpoint>(
      "/fmu/out/manual_control_setpoint", qos_out,
      std::bind(&HandAttitudeNode::on_manual_control, this, std::placeholders::_1));
  sub_cmd_ack_ = create_subscription<px4_msgs::msg::VehicleCommandAck>(
      "/fmu/out/vehicle_command_ack", qos_out,
      std::bind(&HandAttitudeNode::on_command_ack, this, std::placeholders::_1));
  // B5-3 engage permit. VOLATILE reliable (matches the bridge): we must NOT inherit a stale
  // latched "true" on a late join — only a live, freshly-published permit may open the gate, and
  // engage_permit_ok() additionally checks receipt freshness.
  {
    rclcpp::QoS qos_permit(rclcpp::KeepLast(1));
    qos_permit.reliable();   // durability VOLATILE (default)
    sub_engage_permit_ = create_subscription<std_msgs::msg::Bool>(
        "/hand_attitude/engage_permit", qos_permit,
        [this](std_msgs::msg::Bool::SharedPtr m) {
          permit_value_ = m->data;
          permit_rx_    = SysClock::now();
          have_permit_  = true;
        });
    // Bench-arm permit (custom-QGC force_offboard, republished by the bridge, fail-closed). Same
    // VOLATILE rationale. The node forwards it to PX4 as a MAV_CMD_USER_1 heartbeat (lets RC arm
    // straight into OFFBOARD only while live) and disarms if it is withdrawn while armed.
    sub_force_offboard_ = create_subscription<std_msgs::msg::Bool>(
        "/hand_attitude/force_offboard", qos_permit,
        [this](std_msgs::msg::Bool::SharedPtr m) {
          fo_value_ = m->data;
          fo_rx_    = SysClock::now();
          have_fo_  = true;
          if (fo_value_) fo_ever_true_ = true;
        });
  }

  pub_ocm_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
      "/fmu/in/offboard_control_mode", qos_in);
  pub_asp_ = create_publisher<px4_msgs::msg::VehicleAttitudeSetpoint>(
      "/fmu/in/vehicle_attitude_setpoint", qos_in);
  pub_cmd_ = create_publisher<px4_msgs::msg::VehicleCommand>(
      "/fmu/in/vehicle_command", qos_in);

  init_shm();

  const auto period = std::chrono::duration<double>(1.0 / tick_hz_);
  tick_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&HandAttitudeNode::on_tick, this));
  last_tick_ = now();

  RCLCPP_INFO(get_logger(),
              "hand_attitude_controller up: tick=%.0fHz rc_mode=%s thrust_cmd=%.2f "
              "max_tilt=%.0f° motor_test=%s",
              tick_hz_, rc_mode_.c_str(), thrust_cmd_, max_tilt_deg_,
              motor_test_enabled_ ? "on" : "off");
}

HandAttitudeNode::~HandAttitudeNode() {
  rzv2h_shm::shm_consumer_close(hand_q_);
}

// ───────────────────────────── parameters ──────────────────────────────────

void HandAttitudeNode::declare_parameters() {
  declare_parameter<std::string>("shm_name", "/rzv2h_hand");
  declare_parameter<double>("tick_hz", 50.0);
  declare_parameter<double>("stale_ms", 150.0);

  declare_parameter<int>("quality.min_crop_px", 100);
  declare_parameter<int>("quality.min_vec_px", 30);
  declare_parameter<int>("quality.edge_margin_px", 10);
  declare_parameter<double>("quality.foreshorten_lo", 0.5);
  declare_parameter<double>("quality.foreshorten_hi", 2.0);
  declare_parameter<int>("quality.open_palm_min_fingers", 4);

  declare_parameter<int>("neutral.stable_window_frames", 10);   // legacy (unused; kept for compat)
  declare_parameter<double>("neutral.stable_window_ms", 400.0);
  declare_parameter<int>("neutral.stable_min_samples", 4);
  declare_parameter<double>("neutral.stable_roll_stddev_deg", 4.0);
  declare_parameter<double>("neutral.debounce_ms", 300.0);
  declare_parameter<double>("neutral.upright_max_deg", 20.0);
  declare_parameter<double>("neutral.wrist_below_norm", 0.80);

  declare_parameter<int>("roll.sign", 1);
  declare_parameter<bool>("roll.camera_mirror_x", true);
  declare_parameter<double>("roll.deadband_deg", 3.0);
  declare_parameter<double>("roll.max_tilt_deg", 15.0);
  declare_parameter<double>("roll.rate_limit_dps", 30.0);
  declare_parameter<double>("roll.ema_alpha", 0.3);

  declare_parameter<std::string>("rc_gate.mode", "offboard_implicit");
  declare_parameter<double>("rc_gate.aux_on", 0.6);
  declare_parameter<double>("rc_gate.aux_off", 0.4);
  declare_parameter<double>("rc_gate.rx_fresh_ms", 200.0);

  declare_parameter<double>("freshness.att_fresh_ms", 100.0);
  declare_parameter<double>("freshness.status_fresh_ms", 1000.0);
  declare_parameter<double>("freshness.control_mode_fresh_ms", 1000.0);
  declare_parameter<double>("freshness.att_stale_grace_ms", 300.0);

  declare_parameter<bool>("thrust.motor_test_enabled", true);
  declare_parameter<double>("thrust.cmd", 0.30);
  declare_parameter<double>("thrust.ramp_s", 2.0);
  declare_parameter<double>("thrust.hold_factor", 0.0);
  // Lock-loss behaviour: on lost lock the FSM holds level at thrust_cmd*lost_hold_factor and stays
  // armed+OFFBOARD (no disarm) while the agent re-locks the best hand. Default 0.0 = motors at idle
  // MINIMUM immediately (no hover-hold delay); 1.0 = keep hover thrust. Land-disarm must be off
  // (COM_DISARM_LAND<=0, config.txt) so PX4 doesn't auto-disarm on the static rig.
  // hold.disarm_on_lock_loss = false keeps the drone armed on lost (waits for re-lock); true
  // restores the bench dead-man disarm.
  declare_parameter<double>("thrust.lost_hold_factor", 0.0);
  declare_parameter<bool>("hold.disarm_on_lock_loss", false);
  // Yaw-follow (active-track-style): while ENGAGED, yaw to keep the locked hand centred in-frame.
  // Visual servo through the drone camera. sign flips the yaw direction (camera mount/mirror).
  declare_parameter<bool>("yaw_follow.enabled", true);
  declare_parameter<double>("yaw_follow.kp", 1.2);
  declare_parameter<double>("yaw_follow.deadband", 0.04);
  declare_parameter<double>("yaw_follow.rate_max", 0.5);
  declare_parameter<double>("yaw_follow.sign", 1.0);

  declare_parameter<double>("px4_params_expected.COM_OF_LOSS_T", 0.5);
  declare_parameter<int>("px4_params_expected.COM_OBL_RC_ACT", 7);
  declare_parameter<int>("px4_params_expected.RC_MAP_AUX1", 9);

  declare_parameter<std::string>("preflight.result_file", "");
  declare_parameter<double>("preflight.max_age_s", 30.0);
  declare_parameter<double>("recapture_ms", 1000.0);

  declare_parameter<double>("graph_guard.period_ms", 20.0);
  declare_parameter<double>("graph_guard.settle_ms", 2000.0);
  declare_parameter<double>("graph_guard.disarm_wait_ms", 1000.0);
  declare_parameter<int>("graph_guard.disarm_retry_max", 3);

  // B5-3 engage permit (additive, opt-in). Default false → no behavior change.
  declare_parameter<bool>("engage.permit_required", false);
  declare_parameter<double>("engage.permit_fresh_ms", 1500.0);

  declare_parameter<int>("mavlink_ids.source_system", 1);
  declare_parameter<int>("mavlink_ids.source_component", 191);
  declare_parameter<int>("mavlink_ids.target_system", 1);
  declare_parameter<int>("mavlink_ids.target_component", 1);
}

void HandAttitudeNode::load_parameters() {
  shm_name_ = get_parameter("shm_name").as_string();
  tick_hz_  = get_parameter("tick_hz").as_double();
  stale_ms_ = get_parameter("stale_ms").as_double();

  quality_.min_crop_px           = static_cast<int>(get_parameter("quality.min_crop_px").as_int());
  quality_.min_vec_px            = static_cast<int>(get_parameter("quality.min_vec_px").as_int());
  quality_.edge_margin_px        = static_cast<int>(get_parameter("quality.edge_margin_px").as_int());
  quality_.foreshorten_lo        = get_parameter("quality.foreshorten_lo").as_double();
  quality_.foreshorten_hi        = get_parameter("quality.foreshorten_hi").as_double();
  quality_.open_palm_min_fingers = static_cast<int>(get_parameter("quality.open_palm_min_fingers").as_int());

  stable_window_frames_   = static_cast<int>(get_parameter("neutral.stable_window_frames").as_int());
  stable_window_ms_       = get_parameter("neutral.stable_window_ms").as_double();
  stable_min_samples_     = static_cast<int>(get_parameter("neutral.stable_min_samples").as_int());
  stable_roll_stddev_deg_ = get_parameter("neutral.stable_roll_stddev_deg").as_double();
  debounce_ms_            = get_parameter("neutral.debounce_ms").as_double();
  upright_max_deg_        = get_parameter("neutral.upright_max_deg").as_double();
  wrist_below_norm_       = get_parameter("neutral.wrist_below_norm").as_double();

  roll_sign_       = static_cast<double>(get_parameter("roll.sign").as_int());
  camera_mirror_x_ = get_parameter("roll.camera_mirror_x").as_bool();
  deadband_deg_    = get_parameter("roll.deadband_deg").as_double();
  max_tilt_deg_    = get_parameter("roll.max_tilt_deg").as_double();
  rate_limit_dps_  = get_parameter("roll.rate_limit_dps").as_double();
  ema_alpha_       = get_parameter("roll.ema_alpha").as_double();

  rc_mode_     = get_parameter("rc_gate.mode").as_string();
  aux_on_      = get_parameter("rc_gate.aux_on").as_double();
  aux_off_     = get_parameter("rc_gate.aux_off").as_double();
  rx_fresh_ms_ = get_parameter("rc_gate.rx_fresh_ms").as_double();

  att_fresh_ms_          = get_parameter("freshness.att_fresh_ms").as_double();
  status_fresh_ms_       = get_parameter("freshness.status_fresh_ms").as_double();
  control_mode_fresh_ms_ = get_parameter("freshness.control_mode_fresh_ms").as_double();
  att_stale_grace_ms_    = get_parameter("freshness.att_stale_grace_ms").as_double();

  motor_test_enabled_ = get_parameter("thrust.motor_test_enabled").as_bool();
  thrust_cmd_         = get_parameter("thrust.cmd").as_double();
  thrust_ramp_s_      = get_parameter("thrust.ramp_s").as_double();
  hold_factor_        = get_parameter("thrust.hold_factor").as_double();
  lost_hold_factor_   = get_parameter("thrust.lost_hold_factor").as_double();
  disarm_on_lock_loss_ = get_parameter("hold.disarm_on_lock_loss").as_bool();
  yaw_follow_enabled_  = get_parameter("yaw_follow.enabled").as_bool();
  yaw_follow_kp_       = get_parameter("yaw_follow.kp").as_double();
  yaw_follow_deadband_ = get_parameter("yaw_follow.deadband").as_double();
  yaw_follow_rate_max_ = get_parameter("yaw_follow.rate_max").as_double();
  yaw_follow_sign_     = get_parameter("yaw_follow.sign").as_double();

  exp_com_of_loss_t_  = get_parameter("px4_params_expected.COM_OF_LOSS_T").as_double();
  exp_com_obl_rc_act_ = static_cast<int>(get_parameter("px4_params_expected.COM_OBL_RC_ACT").as_int());
  exp_rc_map_aux1_    = static_cast<int>(get_parameter("px4_params_expected.RC_MAP_AUX1").as_int());

  preflight_result_file_ = get_parameter("preflight.result_file").as_string();
  preflight_max_age_s_   = get_parameter("preflight.max_age_s").as_double();
  recapture_ms_          = get_parameter("recapture_ms").as_double();

  graph_period_ms_  = get_parameter("graph_guard.period_ms").as_double();
  graph_settle_ms_  = get_parameter("graph_guard.settle_ms").as_double();
  disarm_wait_ms_   = get_parameter("graph_guard.disarm_wait_ms").as_double();
  disarm_retry_max_ = static_cast<int>(get_parameter("graph_guard.disarm_retry_max").as_int());

  engage_permit_required_  = get_parameter("engage.permit_required").as_bool();
  engage_permit_fresh_ms_  = get_parameter("engage.permit_fresh_ms").as_double();

  sys_src_  = static_cast<int>(get_parameter("mavlink_ids.source_system").as_int());
  comp_src_ = static_cast<int>(get_parameter("mavlink_ids.source_component").as_int());
  sys_tgt_  = static_cast<int>(get_parameter("mavlink_ids.target_system").as_int());
  comp_tgt_ = static_cast<int>(get_parameter("mavlink_ids.target_component").as_int());

  (void)graph_period_ms_;  // graph guard is polled every tick (tick_hz == graph_guard_hz).
}

// ───────────────────────────── preflight (D10) ─────────────────────────────

bool HandAttitudeNode::check_result_file_perms(const std::string& path) const {
  // Parent dir must not be world-writable (sticky-bit dirs like /tmp still fail here, which is
  // intentional — put the result-file in a private dir). The file itself is checked via fstat
  // on the open fd in admit_preflight() to avoid a TOCTOU between the check and the read.
  auto slash = path.find_last_of('/');
  const std::string dir = (slash == std::string::npos) ? "." : path.substr(0, slash);
  struct ::stat dst {};
  if (::stat(dir.c_str(), &dst) != 0) return false;
  if (dst.st_mode & S_IWOTH) return false;
  return true;
}

bool HandAttitudeNode::admit_preflight() {
  if (preflight_result_file_.empty()) {
    RCLCPP_ERROR(get_logger(), "preflight.result_file is empty — cannot admit");
    return false;
  }
  const std::string& path = preflight_result_file_;

  if (!check_result_file_perms(path)) {
    RCLCPP_ERROR(get_logger(), "preflight result-file parent dir rejected: %s", path.c_str());
    return false;
  }

  // Open once with O_NOFOLLOW (refuse a symlink at the final component), then fstat + read the
  // SAME fd — no path is re-resolved after the open, so there is no TOCTOU window between the
  // ownership/mode/mtime checks and the content read.
  const int fd = ::open(path.c_str(), O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
  if (fd < 0) {
    RCLCPP_ERROR(get_logger(), "preflight result-file open failed (symlink/missing?): %s",
                 path.c_str());
    return false;
  }
  struct FdGuard { int fd; ~FdGuard() { if (fd >= 0) ::close(fd); } } guard{fd};

  struct ::stat st {};
  if (::fstat(fd, &st) != 0) return false;
  if (!S_ISREG(st.st_mode)) { RCLCPP_ERROR(get_logger(), "preflight: not a regular file"); return false; }
  const uid_t uid = ::getuid();
  if (st.st_uid != uid && st.st_uid != 0) {
    RCLCPP_ERROR(get_logger(), "preflight: bad owner uid=%u", st.st_uid);
    return false;
  }
  if (st.st_mode & (S_IWGRP | S_IWOTH)) {
    RCLCPP_ERROR(get_logger(), "preflight: group/world-writable result-file");
    return false;
  }

  // mtime freshness (CA55-local clock — primary anti-skew check, D6).
  const auto mtime = SysClock::from_time_t(st.st_mtime);
  const double mtime_age_s = std::chrono::duration<double>(SysClock::now() - mtime).count();
  if (!(mtime_age_s >= 0.0 && mtime_age_s <= preflight_max_age_s_)) {
    RCLCPP_ERROR(get_logger(), "preflight result-file mtime stale: age=%.1fs > %.1fs",
                 mtime_age_s, preflight_max_age_s_);
    return false;
  }

  // Read the whole file from the fd we already validated. A valid result-file is tiny; cap the
  // read so a misconfigured path pointing at a huge regular file can't DoS startup.
  std::string content;
  {
    constexpr size_t kMaxResultBytes = 64 * 1024;
    char buf[4096];
    ssize_t n;
    while ((n = ::read(fd, buf, sizeof(buf))) > 0) {
      content.append(buf, static_cast<size_t>(n));
      if (content.size() > kMaxResultBytes) {
        RCLCPP_ERROR(get_logger(), "preflight result-file too large (> %zu B) — rejected",
                     kMaxResultBytes);
        return false;
      }
    }
    if (n < 0) { RCLCPP_ERROR(get_logger(), "preflight result-file read error"); return false; }
  }

  // Content validation (result/expiry/target/values) via the pure, unit-tested validator.
  PreflightExpect e;
  e.now_unix_ms =
      std::chrono::duration<double, std::milli>(SysClock::now().time_since_epoch()).count();
  e.target_system    = sys_tgt_;
  e.target_component = comp_tgt_;
  e.com_of_loss_t    = exp_com_of_loss_t_;
  e.com_obl_rc_act   = exp_com_obl_rc_act_;
  e.check_aux1       = (rc_mode_ == "aux1");
  e.rc_map_aux1      = exp_rc_map_aux1_;

  const PreflightVerdict v = validate_preflight_json(content, e);
  if (!v.ok) {
    RCLCPP_ERROR(get_logger(), "preflight result-file rejected: %s",
                 preflight_reject_name(v.reason));
    return false;
  }
  return true;
}

// ───────────────────────────── SHM ─────────────────────────────────────────

void HandAttitudeNode::init_shm() {
  rzv2h_shm::ShmOpenErr err;
  rzv2h_shm::ShmGuardSnapshot snap;
  hand_q_ = rzv2h_shm::shm_consumer_open<rzv2h_shm::ShmHandQueue>(
      shm_name_.c_str(), err, &snap);

  if (err == rzv2h_shm::ShmOpenErr::abi_mismatch) {
    // Stale binary deployed — a real error; throw so systemd restarts the pair.
    RCLCPP_FATAL(get_logger(),
                 "SHM ABI mismatch on %s: magic=0x%08x abi=%u qsz=%u cap=%u",
                 shm_name_.c_str(), snap.magic, snap.abi_ver, snap.queue_sz, snap.queue_cap);
    throw std::runtime_error("SHM ABI mismatch");
  }
  if (hand_q_) {
    const uint32_t ep = hand_q_->epoch.load(std::memory_order_acquire);
    if (!(ep & 1u)) {
      hand_epoch_ = ep;
      shm_retries_ = 0;
      RCLCPP_INFO(get_logger(), "SHM hand queue opened: %s (epoch=%u)", shm_name_.c_str(), ep);
      return;
    }
    rzv2h_shm::shm_consumer_close(hand_q_);
    hand_q_ = nullptr;
  }
  // Not ready — retry. Unlike the gesture classifier we do NOT make this fatal: the
  // controller must keep ticking (DISABLED / level) even when the agent isn't streaming hands.
  schedule_shm_retry();
}

void HandAttitudeNode::schedule_shm_retry() {
  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                       "waiting for SHM hand queue from agent on %s…", shm_name_.c_str());
  shm_retry_timer_ = create_wall_timer(std::chrono::milliseconds(200), [this]() {
    shm_retry_timer_->cancel();
    shm_retry_timer_.reset();
    init_shm();
  });
}

void HandAttitudeNode::drain_hand_shm() {
  if (!hand_q_) { have_hand_ = false; return; }

  const uint32_t ep_before = hand_q_->epoch.load(std::memory_order_acquire);
  if (ep_before & 1u) return;  // producer mid-reset — skip this tick

  // Producer restarted (new even epoch) → reconnect; discard this tick's frames.
  if (ep_before != hand_epoch_) {
    RCLCPP_INFO(get_logger(), "SHM hand epoch changed (%u→%u) — reconnecting",
                hand_epoch_, ep_before);
    rzv2h_shm::shm_consumer_close(hand_q_);
    hand_q_ = nullptr;
    have_neutral_ = false;
    // Discard the stability window too: roll samples captured before the producer restart must
    // not count toward stable_ on the new epoch (their capture_ts are from the old timeline), or
    // the controller could admit ENGAGED on stale pre-restart samples.
    theta_window_.clear();
    theta_t_us_.clear();
    stable_ = false;
    have_hand_ = false;   // new producer epoch → drop the retained frame
    init_shm();
    return;
  }

  rzv2h_shm::ShmHandFrame tmp;
  bool got = false;
  while (hand_q_->pop(tmp)) {  // drain to the newest frame (push drops newest when full)
    latest_hand_ = tmp;
    got = true;
  }

  const uint32_t ep_after = hand_q_->epoch.load(std::memory_order_acquire);
  if ((ep_after & 1u) || ep_after != ep_before) {
    // Reset straddled the drain — the frame may predate it. Discard, retry next tick.
    return;
  }
  if (got) { have_hand_ = true; hand_rx_us_ = static_cast<int64_t>(now_us_sys()); }  // local rx stamp
  // If no new frame this tick, RETAIN the previous have_hand_/latest_hand_: the agent pushes
  // hand frames at ~30 Hz while we tick at 50 Hz, so ~40% of ticks see no new frame. Without
  // retention have_hand_ drops every other tick and the engage hold-timer keeps resetting.
  // process_hand()'s stale_ms age-check on latest_hand_ expires a genuinely stale hold.
}

// ───────────────────────────── callbacks ───────────────────────────────────

void HandAttitudeNode::on_status(px4_msgs::msg::VehicleStatus::SharedPtr msg) {
  arming_state_ = msg->arming_state;
  nav_state_    = msg->nav_state;
  have_status_  = true;
  status_rx_    = SysClock::now();
}

void HandAttitudeNode::on_control_mode(px4_msgs::msg::VehicleControlMode::SharedPtr msg) {
  offboard_enabled_  = msg->flag_control_offboard_enabled;
  have_control_mode_ = true;
  control_mode_rx_   = SysClock::now();
}

void HandAttitudeNode::on_attitude(px4_msgs::msg::VehicleAttitude::SharedPtr msg) {
  att_q_ = msg->q;  // PX4 stores [w,x,y,z]
  att_ever_fresh_ = true;
  att_rx_ = SysClock::now();
}

void HandAttitudeNode::on_manual_control(px4_msgs::msg::ManualControlSetpoint::SharedPtr msg) {
  mcs_valid_  = msg->valid;
  mcs_source_ = msg->data_source;
  mcs_aux1_   = msg->aux1;
  have_manual_ = true;
  manual_rx_  = SysClock::now();
}

void HandAttitudeNode::on_command_ack(px4_msgs::msg::VehicleCommandAck::SharedPtr msg) {
  // ACK carries only target_*; Commander copies the source ids of our command into the
  // ACK's target_* (DD-R9). Filter so a QGC/other-component disarm ACK is ignored.
  if (msg->target_system != static_cast<uint8_t>(sys_src_) ||
      msg->target_component != static_cast<uint16_t>(comp_src_)) {
    return;
  }
  if (msg->command != px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM) return;
  using Ack = px4_msgs::msg::VehicleCommandAck;
  if (msg->result == Ack::VEHICLE_CMD_RESULT_DENIED ||
      msg->result == Ack::VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED ||
      msg->result == Ack::VEHICLE_CMD_RESULT_FAILED ||
      msg->result == Ack::VEHICLE_CMD_RESULT_UNSUPPORTED) {
    pending_disarm_denied_ = true;
    RCLCPP_WARN(get_logger(), "disarm ACK rejected (result=%u)", msg->result);
  }
}

// ───────────────────────────── tick ────────────────────────────────────────

uint64_t HandAttitudeNode::now_us_sys() const {
  return static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(
          SysClock::now().time_since_epoch()).count());
}

uint64_t HandAttitudeNode::px4_stamp_us() const {
  return static_cast<uint64_t>(now().nanoseconds() / 1000);
}

bool HandAttitudeNode::fresh(const SysClock::time_point& rx, double max_ms) const {
  const double age_ms = std::chrono::duration<double, std::milli>(SysClock::now() - rx).count();
  return age_ms >= 0.0 && age_ms <= max_ms;
}

bool HandAttitudeNode::graph_violation() {
  const double up_ms =
      std::chrono::duration<double, std::milli>(SysClock::now() - start_time_).count();
  if (up_ms < graph_settle_ms_) return false;  // let the graph settle on startup

  const size_t ocm   = count_publishers("/fmu/in/offboard_control_mode");
  const size_t asp   = count_publishers("/fmu/in/vehicle_attitude_setpoint");
  const size_t traj  = count_publishers("/fmu/in/trajectory_setpoint");
  const size_t rates = count_publishers("/fmu/in/vehicle_rates_setpoint");
  // We own exactly one OCM + one ASP publisher; anything beyond that, or any publisher on
  // the trajectory/rates setpoints, is a foreign controller fighting us for offboard.
  const bool viol = (ocm > 1) || (asp > 1) || (traj > 0) || (rates > 0);
  if (viol) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
        "graph guard: foreign setpoint publisher (ocm=%zu asp=%zu traj=%zu rates=%zu) — HARD_FAIL",
        ocm, asp, traj, rates);
  }
  return viol;
}

bool HandAttitudeNode::compute_enable_on() {
  if (rc_mode_ == "aux1") {
    // Fail-closed: any RC-validity doubt drops enable and clears the hysteresis latch.
    // A non-available channel is reported as NaN (ManualControlSetpoint.msg) — a NaN must
    // never compare its way past the hysteresis into a latched enable.
    if (!have_manual_ || !mcs_valid_ ||
        mcs_source_ != px4_msgs::msg::ManualControlSetpoint::SOURCE_RC ||
        !fresh(manual_rx_, rx_fresh_ms_) || !std::isfinite(mcs_aux1_)) {
      aux_latch_ = false;
      return false;
    }
    if (mcs_aux1_ > aux_on_)       aux_latch_ = true;
    else if (mcs_aux1_ < aux_off_) aux_latch_ = false;
    return aux_latch_;
  }
  // offboard_implicit fallback: the FLTMODE switch position == OFFBOARD is the enable.
  return have_status_ &&
         nav_state_ == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
}

bool HandAttitudeNode::engage_permit_ok() const {
  if (!engage_permit_required_) return true;     // opt-in: disabled → no extra requirement
  // Fail closed: require a permit message, value true, and freshness (a stale/dead publisher must
  // never keep the gate latched open). This is ADDITIVE to compute_enable_on()/flight_ok.
  return have_permit_ && permit_value_ && fresh(permit_rx_, engage_permit_fresh_ms_);
}

void HandAttitudeNode::process_hand() {
  hand_ok_ = is_open_palm_ = upright_ = stable_ = is_fist_ = wrist_below_ = false;
  last_theta_valid_ = false;

  drain_hand_shm();
  if (!have_hand_ || latest_hand_.num_hands == 0) {
    return;  // gap-tolerant: keep stability window (time-pruned on next valid frame)
  }

  // Single best wrist only (producer tracks one most-visible hand; D9 / plan §3).
  const int nh = std::min<int>(latest_hand_.num_hands, rzv2h_shm::SHM_MAX_HANDS);
  if (nh <= 0) { return; }  // gap-tolerant: keep stability window (time-pruned on next valid frame)
  const rzv2h_shm::ShmHandDet& h = latest_hand_.hands[0];

  // Stale gate keyed on the LOCAL rx time of the last NEW frame, with clock-rewind
  // guard (D5): 0 <= age <= STALE. Using local rx time (not the payload capture_ts) means a buggy
  // producer that keeps writing a fresh/future timestamp with frozen content cannot stay engaged.
  const int64_t age_us = static_cast<int64_t>(now_us_sys()) - hand_rx_us_;
  if (age_us < 0 || age_us > static_cast<int64_t>(stale_ms_ * 1000.0)) {
    return;  // gap-tolerant: keep stability window (time-pruned on next valid frame)
  }

  std::array<HandLm, 21> lm;
  bool lm_finite = (h.crop_size > 0);
  for (int i = 0; i < 21; ++i) {
    lm[i] = HandLm{static_cast<double>(h.lm[i].x), static_cast<double>(h.lm[i].y),
                   static_cast<double>(h.lm[i].z)};
    if (!std::isfinite(lm[i].x) || !std::isfinite(lm[i].y)) lm_finite = false;
  }
  // Fail-closed BEFORE any classification: NaN landmarks would make build_hand_ctx see no
  // extended fingers and spuriously report is_fist=true (MINOR). Treat as no valid hand.
  if (!lm_finite) { return; }  // gap-tolerant: keep stability window (time-pruned on next valid frame)

  // Independent shape classification (open-palm / fist) so ENGAGED can distinguish a
  // deliberate fist-HOLD from a lost hand even though compute_roll gates on open-palm.
  std::array<gesture_classifier::HandPt, 21> cam;
  const double cs = static_cast<double>(h.crop_size);
  for (int i = 0; i < 21; ++i) {
    cam[i].x = h.crop_x + lm[i].x * cs;
    cam[i].y = h.crop_y + lm[i].y * cs;
  }
  if (const auto ctx = gesture_classifier::build_hand_ctx(cam)) {
    is_open_palm_ = gesture_classifier::is_open_palm(*ctx, quality_.open_palm_min_fingers);
    is_fist_      = gesture_classifier::is_fist(*ctx);
  }

  // wrist vertical position (lowered hand → near bottom of frame).
  if (latest_hand_.frame_h > 0) {
    const double wrist_cam_y = h.crop_y + lm[gesture_classifier::H_WRIST].y * cs;
    wrist_below_ = (wrist_cam_y / static_cast<double>(latest_hand_.frame_h)) > wrist_below_norm_;
  }

  // horizontal hand centre (landmark centroid, normalized [0,1]) → yaw-follow visual servo.
  if (latest_hand_.frame_w > 0) {
    double sx = 0.0;
    for (int i = 0; i < 21; ++i) sx += cam[i].x;
    hand_cx_norm_  = (sx / 21.0) / static_cast<double>(latest_hand_.frame_w);
    hand_cx_valid_ = true;
  }

  const RollResult roll = compute_roll(
      lm, h.crop_x, h.crop_y, h.crop_size,
      static_cast<int>(latest_hand_.frame_w), static_cast<int>(latest_hand_.frame_h), quality_);
  if (!roll.valid) {
    return;  // gap-tolerant: keep stability window (time-pruned on next valid frame)
  }

  const double theta_signed = camera_mirror_x_ ? -roll.theta : roll.theta;
  last_theta_signed_ = theta_signed;
  last_theta_valid_  = true;
  hand_ok_ = true;

  // upright = pointing up = |theta_signed| within the upright band.
  upright_ = std::fabs(theta_signed) <= upright_max_deg_ * kDeg2Rad;

  // stable = enough valid samples within a TIME window + roll stddev under threshold.
  // Gap-tolerant: a brief detection dropout no longer wipes the window (the invalid-frame
  // returns above don't clear it), so the stability gate survives the intermittent valid-hand
  // rate the detector produces. One sample per distinct frame (dedup by capture_ts) so 50 Hz
  // ticks re-reading the same SHM frame can't inflate the count.
  const int64_t t_us = static_cast<int64_t>(latest_hand_.capture_ts_us);
  if (theta_t_us_.empty() || theta_t_us_.back() != t_us) {
    theta_window_.push_back(theta_signed);
    theta_t_us_.push_back(t_us);
  }
  const int64_t win_us = static_cast<int64_t>(stable_window_ms_ * 1000.0);
  while (theta_t_us_.size() > 1 && (t_us - theta_t_us_.front()) > win_us) {
    theta_t_us_.pop_front();
    theta_window_.pop_front();
  }
  if (static_cast<int>(theta_window_.size()) >= stable_min_samples_) {
    const double mean =
        std::accumulate(theta_window_.begin(), theta_window_.end(), 0.0) / theta_window_.size();
    double var = 0.0;
    for (double v : theta_window_) var += (v - mean) * (v - mean);
    var /= theta_window_.size();
    stable_ = std::sqrt(var) <= stable_roll_stddev_deg_ * kDeg2Rad;
  }
}

FsmInputs HandAttitudeNode::build_inputs(double dt) {
  FsmInputs in;
  in.dt = dt;
  in.preflight_ok = preflight_ok_;
  in.graph_violation = graph_violation();

  const bool att_fresh = att_ever_fresh_ && fresh(att_rx_, att_fresh_ms_);
  in.att_ever_fresh = att_ever_fresh_;
  in.att_fresh = att_fresh;
  in.att_stale_after_valid = att_ever_fresh_ && !att_fresh;

  const bool status_fresh = have_status_ && fresh(status_rx_, status_fresh_ms_);
  const bool cm_fresh     = have_control_mode_ && fresh(control_mode_rx_, control_mode_fresh_ms_);
  const bool armed = have_status_ &&
      arming_state_ == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
  const bool offboard = have_control_mode_ && offboard_enabled_;

  in.flight_ok = status_fresh && cm_fresh && armed && offboard && att_fresh;
  // enable_on = RC/offboard gate AND (optional) engage permit. The permit only ADDS a requirement;
  // it can never enable on its own (compute_enable_on() must still hold).
  in.enable_on = compute_enable_on() && engage_permit_ok();
  in.last_known_armed_or_offboard = armed || offboard;

  process_hand();
  in.hand_ok       = hand_ok_;
  in.is_open_palm  = is_open_palm_;
  in.upright       = upright_;
  in.stable        = stable_;
  in.is_fist       = is_fist_;
  in.wrist_below   = wrist_below_;

  in.disarmed = status_fresh &&
      arming_state_ == px4_msgs::msg::VehicleStatus::ARMING_STATE_DISARMED;
  in.disarm_denied = pending_disarm_denied_;
  pending_disarm_denied_ = false;
  return in;
}

void HandAttitudeNode::on_tick() {
  const auto t_now = now();
  double dt = (last_tick_.nanoseconds() == 0) ? (1.0 / tick_hz_)
                                              : (t_now - last_tick_).seconds();
  if (dt <= 0.0 || dt > 1.0) dt = 1.0 / tick_hz_;  // guard against time jumps
  last_tick_ = t_now;

  const FsmInputs in = build_inputs(dt);
  const FsmOutput out = fsm_->step(in);

  // Valid-hand rate diagnostics: the throttled state log shows one tick/sec, not the true
  // valid-frame rate over the 50 Hz loop. Count and emit once/sec, then reset.
  ++tick_total_count_;
  if (in.hand_ok) ++hand_valid_count_;
  const double rate_dt = (last_rate_log_.nanoseconds() == 0) ? 0.0 : (t_now - last_rate_log_).seconds();
  if (rate_dt >= 1.0) {
    const double pct = tick_total_count_ ? (100.0 * hand_valid_count_ / tick_total_count_) : 0.0;
    RCLCPP_INFO(get_logger(), "valid-hand: %u/%u (%.0f%%) stable_win=%zu over %.1fs",
                hand_valid_count_, tick_total_count_, pct, theta_window_.size(), rate_dt);
    hand_valid_count_ = 0;
    tick_total_count_ = 0;
    last_rate_log_ = t_now;
  } else if (last_rate_log_.nanoseconds() == 0) {
    last_rate_log_ = t_now;
  }

  // ── roll filter bookkeeping ──
  if (out.reset_roll_filter) { roll_f_ = 0.0; ema_state_ = 0.0; }
  if (out.capture_neutral && last_theta_valid_) {
    theta_neutral_ = last_theta_signed_;
    have_neutral_ = true;
    roll_f_ = 0.0;
    ema_state_ = 0.0;
  }
  if (out.use_hand_roll && last_theta_valid_ && have_neutral_) {
    const double deadband = deadband_deg_ * kDeg2Rad;
    const double max_tilt = max_tilt_deg_ * kDeg2Rad;
    const double rate     = rate_limit_dps_ * kDeg2Rad;
    const double roll_raw = roll_sign_ * wrap_pi(last_theta_signed_ - theta_neutral_);
    ema_state_ = ema(ema_state_, roll_raw, ema_alpha_);
    const double db = apply_deadband(ema_state_, deadband);
    const double cl = clampd(db, -max_tilt, max_tilt);
    roll_f_ = rate_limit(roll_f_, cl, rate, dt);
  }

  // ── thrust ramp (D6) ──
  if (out.thrust_immediate_zero || !motor_test_enabled_) {
    thrust_now_ = 0.0;
  } else {
    const double full = (thrust_cmd_ > 0.0) ? thrust_cmd_ : 1.0;
    const double rate = full / std::max(thrust_ramp_s_, 1e-3);
    thrust_now_ = rate_limit(thrust_now_, out.thrust_target, rate, dt);
  }

  // ── publish ──
  if (out.emit_ocm) publish_ocm();
  if (out.emit_asp) publish_asp(out.use_hand_roll, thrust_now_);
  if (out.request_disarm) publish_disarm();

  // ── bench-arm permit forwarding + heartbeat-loss disarm (custom-QGC force_offboard) ──
  // While the permit is live, forward it to PX4 as a MAV_CMD_USER_1 heartbeat (~2 Hz) so Commander
  // permits RC arming straight into OFFBOARD only while fresh. If it is withdrawn (QGC toggle off or
  // link lost) while armed, disarm — the contract's "heartbeats stop > 2 s → DISARM". The fo_ever_
  // true_ latch keeps this from touching a vehicle that was never in the force_offboard regime.
  // Decimated off the tick so it runs ~2 Hz regardless of tick_hz_.
  {
    const bool fo_ok = have_fo_ && fo_value_ && fresh(fo_rx_, fo_fresh_ms_);
    const bool armed = arming_state_ == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
    if (++fo_tick_div_ >= std::max(1, static_cast<int>(std::lround(tick_hz_ / 2.0)))) {
      fo_tick_div_ = 0;
      if (fo_ok) {
        publish_bench_permit();
      } else if (fo_ever_true_ && armed && disarm_on_lock_loss_) {
        // Legacy bench dead-man: force_offboard withdrawn while armed → disarm.
        // Disabled by default now (hold.disarm_on_lock_loss=false): on lock loss the
        // FSM keeps the drone level at hover thrust (HOLD) and waits for re-lock, so
        // the motors keep spinning instead of cutting. Disarm is via the RC arm switch
        // (RC gate → enable_on) or PX4 failsafes, not force_offboard withdrawal.
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
            "force_offboard withdrawn while armed — disarming (bench safety)");
        publish_disarm();
      } else if (fo_ever_true_ && armed) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
            "force_offboard withdrawn while armed — HOLDING (disarm_on_lock_loss=false)");
      }
    }
  }

  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
      "[%s] flight_ok=%d enable=%d hand_ok=%d palm=%d fist=%d upright=%d stable=%d "
      "raw_roll=%.1f° rawvalid=%d roll_f=%.1f° thrust=%.2f",
      state_name(out.state), in.flight_ok, in.enable_on, in.hand_ok, in.is_open_palm,
      in.is_fist, in.upright, in.stable,
      last_theta_signed_ / kDeg2Rad, (int)last_theta_valid_, roll_f_ / kDeg2Rad, thrust_now_);

  if (out.request_shutdown) {
    RCLCPP_WARN(get_logger(), "HARD_FAIL resolved (disarmed/none) — shutting down");
    rclcpp::shutdown();
  }
}

// ───────────────────────────── publishers ──────────────────────────────────

void HandAttitudeNode::publish_ocm() {
  px4_msgs::msg::OffboardControlMode m;
  m.timestamp = px4_stamp_us();
  m.position = false;
  m.velocity = false;
  m.acceleration = false;
  m.attitude = true;          // attitude-only OFFBOARD (plan §4)
  m.body_rate = false;
  m.thrust_and_torque = false;
  m.direct_actuator = false;
  pub_ocm_->publish(m);
}

void HandAttitudeNode::publish_asp(bool use_hand_roll, double thrust_now) {
  // yaw_safe = current measured yaw (never 0): PX4 consumes q_d directly, and a 0-yaw with a
  // non-zero vehicle yaw would inject a yaw error even at "level" (D4 BLOCKER).
  const double yaw_safe = yaw_from_quat(att_q_);
  const double roll = use_hand_roll ? roll_f_ : 0.0;

  // Yaw-follow (active-track-style): while ENGAGED (use_hand_roll), yaw to keep the locked hand
  // centred horizontally. err = hand centre − frame centre; commanded heading integrates a yaw rate
  // ∝ err. The camera rides the drone, so yawing pulls the hand back toward centre → the loop closes
  // through the image (err→0, no steady droop). Outside ENGAGED we hold the measured yaw (no command)
  // and re-seed the target on the next engage, so heading never jumps.
  double yaw_cmd = yaw_safe;
  float  yaw_ff  = 0.0f;
  if (yaw_follow_enabled_ && use_hand_roll && hand_cx_valid_) {
    if (!yaw_captured_) { yaw_target_ = yaw_safe; yaw_captured_ = true; }
    double err = hand_cx_norm_ - 0.5;
    if (std::fabs(err) < yaw_follow_deadband_) err = 0.0;
    double rate = std::clamp(yaw_follow_sign_ * yaw_follow_kp_ * err,
                             -yaw_follow_rate_max_, yaw_follow_rate_max_);
    yaw_target_ += rate / std::max(1.0, tick_hz_);                       // dt = 1/tick
    yaw_target_ = std::atan2(std::sin(yaw_target_), std::cos(yaw_target_));  // wrap to [-π,π]
    yaw_cmd = yaw_target_;
    yaw_ff  = static_cast<float>(rate);
  } else {
    yaw_captured_ = false;
  }

  const Quat q = quat_from_euler(roll, 0.0, yaw_cmd);

  px4_msgs::msg::VehicleAttitudeSetpoint m;
  m.timestamp = px4_stamp_us();
  m.yaw_sp_move_rate = yaw_ff;
  m.q_d = {static_cast<float>(q.w), static_cast<float>(q.x),
           static_cast<float>(q.y), static_cast<float>(q.z)};  // Hamilton [w,x,y,z]
  m.thrust_body = {0.0f, 0.0f, static_cast<float>(-thrust_now)};  // mc: thrust_body[2] = -throttle
  m.reset_integral = false;
  m.fw_control_yaw_wheel = false;
  pub_asp_->publish(m);
}

void HandAttitudeNode::publish_bench_permit() {
  // MAV_CMD_USER_1 (31010): RZ/V demo bench-arm runtime permit. param1=1 = permit the COM_FORCE_OF_ARM
  // RC-into-OFFBOARD bypass; PX4 Commander gates its 2 s freshness. No motion/mode side-effect.
  px4_msgs::msg::VehicleCommand m;
  m.timestamp = px4_stamp_us();
  m.command = 31010u;   // MAV_CMD_USER_1 — must match kRzvBenchArmPermitCmd in PX4 Commander.cpp
  m.param1 = 1.0f;
  m.target_system = static_cast<uint8_t>(sys_tgt_);
  m.target_component = static_cast<uint8_t>(comp_tgt_);
  m.source_system = static_cast<uint8_t>(sys_src_);
  m.source_component = static_cast<uint16_t>(comp_src_);
  m.from_external = true;
  pub_cmd_->publish(m);
}

void HandAttitudeNode::publish_disarm() {
  // Explicit DISARM (Phase 1 props-off: NO force magic — param2=0). HARD_FAIL only.
  px4_msgs::msg::VehicleCommand m;
  m.timestamp = px4_stamp_us();
  m.command = px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM;
  m.param1 = 0.0f;   // 0 = disarm
  m.param2 = 0.0f;   // NOT 21196 — no force (Phase 2 designs its own abort, plan D5)
  m.target_system = static_cast<uint8_t>(sys_tgt_);
  m.target_component = static_cast<uint8_t>(comp_tgt_);
  m.source_system = static_cast<uint8_t>(sys_src_);
  m.source_component = static_cast<uint16_t>(comp_src_);  // VehicleCommand.source_component is uint16
  m.from_external = true;
  pub_cmd_->publish(m);
  RCLCPP_WARN(get_logger(), "HARD_FAIL: published explicit DISARM (tgt %d/%d, src %d/%d)",
              sys_tgt_, comp_tgt_, sys_src_, comp_src_);
}

}  // namespace hand_attitude_controller

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  // Single-threaded executor: SHM drain + tick share node state without a mutex (DD-R2).
  auto node = std::make_shared<hand_attitude_controller::HandAttitudeNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
