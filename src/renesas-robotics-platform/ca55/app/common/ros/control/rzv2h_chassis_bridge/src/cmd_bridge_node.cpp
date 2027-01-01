// SPDX-License-Identifier: Apache-2.0
//
// cmd_bridge_node — Phase 4 V1 CA55 bridge for /cmd_vel -> /wl/in/cmd_body.
//
// The rclcpp/Node lives here; all conversion logic is in
// rzv2h_chassis_bridge::CmdBridge (header-only ROS msg types, no rclcpp).
//
// Spec: docs/wl_chassis_interfaces.md §"Phase 4 CA55 bridge contract".
//
// Two-layer safety contract:
//   - Upstream /cmd_vel publisher dies while motion command is active
//       -> this node's stale-input detector (stale_timeout_ms,
//          default 200 ms) zeroes the output.
//   - This node itself dies
//       -> CR8 firmware local-receive-tick watchdog (T_watchdog,
//          default 100 ms on CR8) zeroes the motors.
// Both layers are required.

#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <regex>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rzv2h_chassis_msgs/msg/cmd_body.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"

#include "rzv2h_chassis_bridge/cmd_bridge.hpp"

using namespace std::chrono_literals;

namespace
{

uint64_t steady_now_ms()
{
  return static_cast<uint64_t>(
    std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now().time_since_epoch())
      .count());
}

}  // namespace

class CmdBridgeNode : public rclcpp::Node
{
public:
  CmdBridgeNode()
  : Node("cmd_bridge_node")
  {
    // Declare params with defaults from the contract.
    publish_rate_hz_   = declare_parameter<int>("publish_rate_hz",   50);
    stale_timeout_ms_  = declare_parameter<int>("stale_timeout_ms",  200);
    cmd_vel_topic_     = declare_parameter<std::string>("cmd_vel_topic",  "/cmd_vel");
    cmd_body_topic_    = declare_parameter<std::string>("cmd_body_topic", "/wl/in/cmd_body");

    validate_and_clamp_params();

    bridge_ = std::make_unique<rzv2h_chassis_bridge::CmdBridge>(
      static_cast<uint32_t>(stale_timeout_ms_));

    // QoS per docs:
    //   /cmd_vel       : RELIABLE VOLATILE KEEP_LAST(10) — system defaults.
    //   /wl/in/cmd_body: BEST_EFFORT VOLATILE KEEP_LAST(1) — latest-wins.
    rclcpp::QoS sub_qos(rclcpp::KeepLast(10));
    sub_qos.reliable();

    rclcpp::QoS pub_qos(rclcpp::KeepLast(1));
    pub_qos.best_effort();

    pub_ = create_publisher<rzv2h_chassis_msgs::msg::CmdBody>(cmd_body_topic_, pub_qos);

    sub_ = create_subscription<geometry_msgs::msg::Twist>(
      cmd_vel_topic_, sub_qos,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        const uint64_t before = bridge_->reject_count();
        bridge_->on_cmd_vel(*msg, steady_now_ms());
        if (bridge_->reject_count() != before) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "Rejecting /cmd_vel: non-finite component "
            "(linear=[%.3f,%.3f,%.3f] angular=[%.3f,%.3f,%.3f]). "
            "Output forced to immediate safe-stop until a finite Twist arrives.",
            msg->linear.x, msg->linear.y, msg->linear.z,
            msg->angular.x, msg->angular.y, msg->angular.z);
        }
      });

    // Use microsecond resolution to avoid 1000/rate integer truncation.
    const auto period = std::chrono::microseconds(
      static_cast<int64_t>(1'000'000.0 / publish_rate_hz_));
    timer_ = create_wall_timer(period, [this]() {
      auto out = bridge_->tick(steady_now_ms());
      pub_->publish(out);
    });

    // ── Duplicate /cmd_vel publisher diagnostics ──────
    // Runs in a low-rate (1 Hz) timer, NEVER in the 50 Hz publish path, because
    // DDS graph introspection is slow / eventually-consistent. Detects a second
    // /cmd_vel publisher (e.g. a stray second follower in a misconfigured launch,
    // or a debug `ros2 topic pub`). last-writer-wins on /cmd_vel makes >1 active
    // publisher an arbitration hazard.
    enable_pub_diag_  = declare_parameter<bool>("enable_cmd_vel_publisher_diagnostics", true);
    max_allowed_pubs_ = declare_parameter<int>("max_allowed_active_cmd_vel_publishers", 1);
    allowed_pubs_     = declare_parameter<std::vector<std::string>>(
      "allowed_cmd_vel_publishers", std::vector<std::string>{});
    if (allowed_pubs_.empty()) {
      // Runtime-resolved default: match rzv2h_follow_twist in any
      // namespace rather than hard-coding a root-namespace path.
      allowed_pubs_ = {"re:(^|/)rzv2h_follow_twist$"};
    }
    // Pre-compile + validate allowlist regexes ONCE: a bad
    // pattern must be loud at config time, not silently treated as non-match on
    // every 1 Hz sample.
    for (const auto & entry : allowed_pubs_) {
      if (entry.rfind("re:", 0) == 0) {
        const std::string pat = entry.substr(3);
        try {
          allowed_regexes_.emplace_back(pat);
        } catch (const std::regex_error & e) {
          RCLCPP_ERROR(
            get_logger(),
            "Invalid allowed_cmd_vel_publishers regex '%s': %s. "
            "This entry will never match; fix the parameter.",
            pat.c_str(), e.what());
        }
      } else {
        allowed_exact_.push_back(entry);
      }
    }

    if (enable_pub_diag_) {
      diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
      // Grace timing uses steady_clock (NOT now()/ROS clock) so
      // that the 3 s startup grace cannot get stuck if use_sim_time is ever enabled
      // without a /clock publisher. create_wall_timer is also wall/steady-driven,
      // so the two are consistent.
      diag_start_steady_ = std::chrono::steady_clock::now();
      diag_timer_ = create_wall_timer(
        1s, [this]() { check_cmd_vel_publishers(); });
    }

    RCLCPP_INFO(
      get_logger(),
      "cmd_bridge_node ready: %s -> %s @ %d Hz, stale_timeout_ms=%d. "
      "Safety: upstream stale handled here (%d ms); cmd_bridge crash "
      "handled by CR8 firmware local-tick watchdog.",
      cmd_vel_topic_.c_str(), cmd_body_topic_.c_str(),
      publish_rate_hz_, stale_timeout_ms_, stale_timeout_ms_);
  }

private:
  // Normalised publisher identity "<namespace><name>": root ns -> "/name",
  // nested ns -> "/ns/name". Comparison keys, not package/executable identity.
  static std::string normalize_identity(const std::string & ns, const std::string & name)
  {
    if (ns.empty() || ns == "/") return "/" + name;
    return ns + "/" + name;
  }

  bool is_allowed(const std::string & id) const
  {
    for (const auto & e : allowed_exact_) {
      if (e == id) return true;
    }
    for (const auto & re : allowed_regexes_) {  // pre-compiled in ctor
      if (std::regex_search(id, re)) return true;
    }
    return false;
  }

  void check_cmd_vel_publishers()
  {
    // 3 s startup grace via steady_clock: immune to
    // use_sim_time / /clock pauses; consistent with create_wall_timer's clock.
    if ((std::chrono::steady_clock::now() - diag_start_steady_) < std::chrono::seconds(3)) {
      return;
    }

    const auto infos = get_publishers_info_by_topic(cmd_vel_topic_);

    std::vector<std::string> all, unexpected;
    for (const auto & info : infos) {
      const std::string id = normalize_identity(info.node_namespace(), info.node_name());
      all.push_back(id);
      if (!is_allowed(id)) unexpected.push_back(id);
    }

    const int count = static_cast<int>(all.size());
    const bool over_max = count > max_allowed_pubs_;
    const bool has_unexpected = !unexpected.empty();
    const bool condition = has_unexpected || over_max;

    // Require TWO consecutive 1 Hz samples to avoid single-sample flicker.
    if (condition) {
      ++consecutive_flag_;
    } else {
      consecutive_flag_ = 0;
    }

    auto join = [](const std::vector<std::string> & v) {
      std::string s;
      for (size_t i = 0; i < v.size(); ++i) { if (i) s += ", "; s += v[i]; }
      return s;
    };

    diagnostic_msgs::msg::DiagnosticArray arr;
    arr.header.stamp = now();
    diagnostic_msgs::msg::DiagnosticStatus st;
    st.name = "cmd_bridge: cmd_vel_publishers";
    st.hardware_id = cmd_vel_topic_;
    auto kv = [&st](const std::string & k, const std::string & v) {
      diagnostic_msgs::msg::KeyValue p; p.key = k; p.value = v; st.values.push_back(p);
    };

    const bool faulted   = condition && consecutive_flag_ >= 2;
    const bool debouncing = condition && consecutive_flag_ < 2;

    // Do NOT publish during the debouncing sub-state (1 bad
    // sample). Publishing an OK header alongside non-empty unexpected/over-max
    // payload values is misleading in aggregators; publishing ERROR/WARN on a
    // single sample re-introduces the flicker we debounce. Suppress this tick;
    // the next 1 Hz sample either confirms the fault (publish ERROR/WARN) or
    // clears it (publish OK on the transition). Steady-state OK heartbeat
    // resumes once consecutive_flag_ is back to 0.
    if (debouncing) {
      RCLCPP_DEBUG(get_logger(),
        "cmd_vel publisher diagnostic debouncing (1/2 consecutive bad samples).");
      return;
    }

    if (faulted) {
      // Severity: ERROR if any unexpected publisher; WARN if all
      // allowlisted but over the active-publisher cap.
      st.level = has_unexpected ? diagnostic_msgs::msg::DiagnosticStatus::ERROR
                                : diagnostic_msgs::msg::DiagnosticStatus::WARN;
      st.message = has_unexpected
        ? "Unexpected /cmd_vel publisher(s) detected (arbitration hazard)."
        : "More allowlisted /cmd_vel publishers than max_allowed_active.";
      was_faulted_ = true;
      if (has_unexpected) {
        RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "Unexpected /cmd_vel publisher(s): [%s]. All publishers: [%s]. "
          "Last-writer-wins on /cmd_vel — this is a command-arbitration hazard.",
          join(unexpected).c_str(), join(all).c_str());
      } else {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "%d /cmd_vel publishers (> max_allowed_active=%d), all allowlisted: [%s].",
          count, max_allowed_pubs_, join(all).c_str());
      }
    } else {
      // OK status (consecutive_flag_ == 0): a diagnostic aggregator retains the
      // last ERROR/WARN, so a resolved transient looks current forever unless we
      // publish a clearing OK. Emit OK on the fault->clear transition AND as a
      // periodic heartbeat so the aggregator always sees a fresh OK.
      st.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      st.message = was_faulted_
        ? "Cleared: /cmd_vel publisher set back within policy."
        : "OK: /cmd_vel publisher set within policy.";
      if (was_faulted_) {
        RCLCPP_INFO(
          get_logger(),
          "Cleared duplicate /cmd_vel publisher condition; now %d publisher(s): [%s].",
          count, join(all).c_str());
      }
      was_faulted_ = false;
    }

    kv("publisher_count", std::to_string(count));
    kv("allowed_count", std::to_string(count - static_cast<int>(unexpected.size())));
    kv("max_allowed_active", std::to_string(max_allowed_pubs_));
    kv("unexpected_publishers", join(unexpected));
    kv("all_publishers", join(all));
    arr.status.push_back(st);
    diag_pub_->publish(arr);
  }

  void validate_and_clamp_params()
  {
    if (publish_rate_hz_ <= 0) {
      RCLCPP_FATAL(
        get_logger(),
        "publish_rate_hz must be > 0 (got %d). Would divide-by-zero on timer setup.",
        publish_rate_hz_);
      throw std::invalid_argument("publish_rate_hz must be > 0");
    }
    if (publish_rate_hz_ > 1000) {
      RCLCPP_FATAL(
        get_logger(),
        "publish_rate_hz must be <= 1000 (got %d). Timer period would be 0 ms.",
        publish_rate_hz_);
      throw std::invalid_argument("publish_rate_hz must be <= 1000");
    }
    if (stale_timeout_ms_ <= 0) {
      RCLCPP_FATAL(
        get_logger(),
        "stale_timeout_ms must be > 0 (got %d).",
        stale_timeout_ms_);
      throw std::invalid_argument("stale_timeout_ms must be > 0");
    }

    // stale_timeout_ms >= 2 * (1000.0 / publish_rate_hz)
    const double period_ms = 1000.0 / static_cast<double>(publish_rate_hz_);
    const double min_stale = 2.0 * period_ms;
    if (static_cast<double>(stale_timeout_ms_) < min_stale) {
      const int clamped = static_cast<int>(std::ceil(min_stale));
      RCLCPP_ERROR(
        get_logger(),
        "stale_timeout_ms=%d is below 2 * publish_period_ms (=%.2f). "
        "Clamping to %d.",
        stale_timeout_ms_, min_stale, clamped);
      stale_timeout_ms_ = clamped;
    }

    if (cmd_vel_topic_.empty()) {
      RCLCPP_FATAL(get_logger(), "cmd_vel_topic must be non-empty.");
      throw std::invalid_argument("cmd_vel_topic must be non-empty");
    }
    if (cmd_body_topic_.empty()) {
      RCLCPP_FATAL(get_logger(), "cmd_body_topic must be non-empty.");
      throw std::invalid_argument("cmd_body_topic must be non-empty");
    }
  }

  int publish_rate_hz_;
  int stale_timeout_ms_;
  std::string cmd_vel_topic_;
  std::string cmd_body_topic_;

  std::unique_ptr<rzv2h_chassis_bridge::CmdBridge> bridge_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr     sub_;
  rclcpp::Publisher<rzv2h_chassis_msgs::msg::CmdBody>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  // Duplicate /cmd_vel publisher diagnostics.
  bool enable_pub_diag_{true};
  int  max_allowed_pubs_{1};
  std::vector<std::string> allowed_pubs_;        // raw param values
  std::vector<std::string> allowed_exact_;       // exact-match identities
  std::vector<std::regex>  allowed_regexes_;     // pre-compiled "re:" patterns
  int  consecutive_flag_{0};
  bool was_faulted_{false};
  std::chrono::steady_clock::time_point diag_start_steady_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::TimerBase::SharedPtr diag_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<CmdBridgeNode>());
  } catch (const std::exception & e) {
    fprintf(stderr, "[cmd_bridge_node] fatal: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
