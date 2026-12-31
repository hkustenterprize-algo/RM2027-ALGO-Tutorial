#pragma once
#include "rclcpp/rclcpp.hpp"
#include "sentry_sim_pkg/sentry.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "std_msgs/msg/string.hpp"

namespace RM2027 {

class SentryController : public rclcpp::Node {
 public:
  SentryController();

 private:
  void onRequest(const std_msgs::msg::Int32MultiArray& msg);

  rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  Sentry sentry_;
};

}  // namespace RM2027
