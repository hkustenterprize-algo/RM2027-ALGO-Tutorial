#pragma once
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

class HiNode : public rclcpp::Node
{
public:
  HiNode();

private:
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
};