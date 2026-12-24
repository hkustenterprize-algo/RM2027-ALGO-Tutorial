#pragma once
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace RM2027
{

class SentryMonitor : public rclcpp::Node
{
public:
  SentryMonitor();

private:
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
  int accepted_count_ = 0;
  int rejected_count_ = 0;
  int batch_count_ = 0;

  void msg_callback(
    const std_msgs::msg::String::SharedPtr msg);

  
};

}