#pragma once

#include "rclcpp/rclcpp.hpp"
#include "sentry_sim_interfaces/msg/posture_request.hpp"

namespace RM2027
{

class CustomCommandSimulator : public rclcpp::Node
{
public:
  CustomCommandSimulator();

private:
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<
    sentry_sim_interfaces::msg::PostureRequest>::SharedPtr publisher_;
  int publish_period_ms_;
  int index_ = 0;
  int round_offset_sec_ = 0;
};

} 