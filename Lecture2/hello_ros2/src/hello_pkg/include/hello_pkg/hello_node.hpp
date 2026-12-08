# pragma once
#include "rclcpp/rclcpp.hpp"

class HelloNode : public rclcpp::Node
{
public:
  HelloNode();

private:
  rclcpp::TimerBase::SharedPtr timer_;  // 保持定时器在节点运行期间有效。
};