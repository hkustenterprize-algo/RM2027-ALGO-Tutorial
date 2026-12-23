#pragma once
#include "rclcpp/rclcpp.hpp"
#include "sentry_sim_pkg/command_simulator.hpp"
#include "sentry_state.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "std_msgs/msg/string.hpp"

namespace RM2027 {
class SentryControllerComponent : public rclcpp::Node {
public:
  SentryControllerComponent(const rclcpp::NodeOptions &);
  SwitchResult switchPosture(int time_s, int posture_id) {
    if (posture_id < 0 || posture_id > 2)
      return SwitchResult::INVALID_POSTURE;

    Posture target = static_cast<Posture>(posture_id);

    if (time_s < 0 || time_s < last_valid_s)
      return SwitchResult::INVALID_TIME;

    last_valid_s = time_s;
    if (target == posture_)
      return SwitchResult::REJECTED_SAME_MODE;

    if (last_switch_s >= 0 && time_s - last_switch_s < cooldown_sec_)
      return SwitchResult::REJECTED_COOLDOWN;

    posture_ = target;
    last_switch_s = time_s;

    return SwitchResult::ACCEPTED;
  };

private:
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr subscription_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  int cooldown_sec_;
  int last_valid_s = -1;
  int last_switch_s = -1;
  Posture posture_ = Posture::MOVE;
};

} // namespace RM2027