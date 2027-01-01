#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "follower_node.hpp"

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<px4_follower::FollowerNode>());
  rclcpp::shutdown();
  return 0;
}
