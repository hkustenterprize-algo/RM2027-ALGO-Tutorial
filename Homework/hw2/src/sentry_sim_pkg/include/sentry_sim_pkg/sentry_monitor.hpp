#pragma once
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace RM2027 {
class SentryMonitor : public rclcpp::Node {
public:
  SentryMonitor();

private:
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;

  int batch_cnt = 0;
  int success_cnt = 0;
  int fail_cnt = 0;
};

} // namespace RM2027