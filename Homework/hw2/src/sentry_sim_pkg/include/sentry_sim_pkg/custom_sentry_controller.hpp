#pragma once

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "sentry_sim_interfaces/msg/posture_request.hpp"

namespace RM2027
{

enum class Posture : int32_t
{
  MOVE = 0,
  ATTACK = 1,
  DEFENSE = 2
};

enum class SwitchResult
{
  ACCEPTED,
  REJECTED_COOLDOWN,
  REJECTED_SAME_MODE
};

class CustomSentryController : public rclcpp::Node
{
public:
  CustomSentryController();

private:
  rclcpp::Subscription<
    sentry_sim_interfaces::msg::PostureRequest>::SharedPtr subscription_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;

  int cooldown_sec_;
  int current_posture_ = 0;
  bool has_switched_ = false;
  int last_switch_time_sec_ = 0;
  bool has_valid_request_ = false;
  int last_valid_time_sec_ = 0;

  void msg_callback(
    const sentry_sim_interfaces::msg::PostureRequest::SharedPtr msg);
};

}
