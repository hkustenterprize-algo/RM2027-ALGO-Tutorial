#pragma once
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace RM2027 {

class SentryMonitor : public rclcpp::Node {
 public:
  SentryMonitor();

 private:
  void onResult(const std_msgs::msg::String& msg);

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
  int ok_ = 0;
  int reject_ = 0;
};

}  // namespace RM2027
