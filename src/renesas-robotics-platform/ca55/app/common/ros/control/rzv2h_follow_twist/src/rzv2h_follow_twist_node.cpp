/**
 * rzv2h_follow_twist_node.cpp
 *
 * Ground-robot object follower — subscribes to ActiveTrack target,
 * publishes geometry_msgs/Twist to /cmd_vel.
 *
 * Migrated from wheel_legged_robot/ros2_ws/src/wl_follower. Note: that source was
 * gitignored (.gitignore "Local debug / test artifacts") and never version-controlled
 * in the WL repo — this migration promotes it to a tracked platform package and is
 * its sole source of truth. There is NO legacy wl_follower in version control to fall
 * back to, so the originally-planned legacy guard / dual-source machinery does not
 * apply. The product-agnostic duplicate-/cmd_vel-publisher diagnostic in
 * cmd_bridge_node remains the guard against stray publishers.
 *
 * Control law:
 *   angular.z = clamp(Kp_yaw * bbox_cx_norm, ±yaw_max)   [turn to center]
 *   linear.x  = clamp(Kp_fwd * (size_desired - size), ±v_max) [advance if small]
 *
 * Output: /cmd_vel (Twist) -> rzv2h_chassis_bridge cmd_bridge_node -> /wl/in/cmd_body.
 */

#include <rclcpp/rclcpp.hpp>
#include <rzv2h_perception_2d_msgs/msg/track2_d.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include <algorithm>
#include <chrono>
#include <mutex>

using namespace std::chrono_literals;
using Track2D = rzv2h_perception_2d_msgs::msg::Track2D;
using Twist = geometry_msgs::msg::Twist;

static float clampf(float v, float lo, float hi) {
    return std::max(lo, std::min(hi, v));
}

class FollowTwistNode : public rclcpp::Node {
public:
    FollowTwistNode() : Node("rzv2h_follow_twist")
    {
        declare_parameter("target_size_ratio", 0.06); // desired bbox/frame area (distance)
        declare_parameter("kp_yaw",            1.0);  // rad/s per normalised pixel
        declare_parameter("kp_fwd",            0.4);  // m/s per size error
        declare_parameter("v_max",             0.5);  // m/s max linear
        declare_parameter("yaw_rate_max",      1.2);  // rad/s max
        declare_parameter("lost_timeout_s",    1.0);  // hover on lost
        declare_parameter("deadband_cx",       0.05); // ignore small cx errors
        declare_parameter("deadband_size",     0.01); // ignore small size errors

        tgt_size_   = static_cast<float>(get_parameter("target_size_ratio").as_double());
        kp_yaw_     = static_cast<float>(get_parameter("kp_yaw").as_double());
        kp_fwd_     = static_cast<float>(get_parameter("kp_fwd").as_double());
        v_max_      = static_cast<float>(get_parameter("v_max").as_double());
        yaw_max_    = static_cast<float>(get_parameter("yaw_rate_max").as_double());
        db_cx_      = static_cast<float>(get_parameter("deadband_cx").as_double());
        db_size_    = static_cast<float>(get_parameter("deadband_size").as_double());
        lost_timeout_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(get_parameter("lost_timeout_s").as_double()));

        rclcpp::QoS qos_in(rclcpp::KeepLast(1));
        qos_in.best_effort();

        sub_target_ = create_subscription<Track2D>(
            "/active_track/target", qos_in,
            [this](const Track2D::SharedPtr m) {
                std::lock_guard<std::mutex> l(mutex_);
                last_target_ = *m;
                if (m->track_id != 0) last_target_time_ = now();
            });

        pub_cmd_vel_ = create_publisher<Twist>("/cmd_vel", rclcpp::QoS(5));

        timer_ = create_wall_timer(50ms, std::bind(&FollowTwistNode::control_loop, this));

        RCLCPP_INFO(get_logger(),
            "rzv2h_follow_twist ready: tgt_size=%.2f, Kp_yaw=%.2f, Kp_fwd=%.2f, v_max=%.2f",
            tgt_size_, kp_yaw_, kp_fwd_, v_max_);
    }

private:
    void control_loop() {
        std::lock_guard<std::mutex> lock(mutex_);

        Twist cmd{};
        bool target_valid = false;

        if (last_target_.track_id != 0) {
            auto elapsed = (now() - last_target_time_).to_chrono<std::chrono::nanoseconds>();
            if (elapsed < lost_timeout_) target_valid = true;
        }

        if (target_valid) {
            // Yaw to center
            float cx = last_target_.bbox_cx_norm;
            if (std::abs(cx) > db_cx_) {
                cmd.angular.z = -clampf(kp_yaw_ * cx, -yaw_max_, yaw_max_);
            }

            // Forward velocity to maintain size (distance proxy)
            float size_err = last_target_.bbox_size_ratio - tgt_size_;
            if (std::abs(size_err) > db_size_) {
                cmd.linear.x = clampf(-kp_fwd_ * size_err, -v_max_, v_max_);
            }

            RCLCPP_DEBUG(get_logger(),
                "follow: cx=%.2f→yaw=%.2f, size=%.3f→vx=%.2f",
                cx, cmd.angular.z, last_target_.bbox_size_ratio, cmd.linear.x);
        } else {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "Target lost — stopping (track_id was %u)", last_target_.track_id);
        }

        pub_cmd_vel_->publish(cmd);
    }

    std::mutex mutex_;
    Track2D last_target_{};
    rclcpp::Time  last_target_time_{0, 0, RCL_STEADY_TIME};

    float tgt_size_, kp_yaw_, kp_fwd_, v_max_, yaw_max_, db_cx_, db_size_;
    std::chrono::nanoseconds lost_timeout_;

    rclcpp::Subscription<Track2D>::SharedPtr sub_target_;
    rclcpp::Publisher<Twist>::SharedPtr            pub_cmd_vel_;
    rclcpp::TimerBase::SharedPtr                   timer_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FollowTwistNode>());
    rclcpp::shutdown();
    return 0;
}
