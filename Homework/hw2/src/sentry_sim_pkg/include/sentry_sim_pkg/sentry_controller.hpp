#pragma once
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "std_msgs/msg/string.hpp"

#include <cstdint>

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

class SentryControllerComponent : public rclcpp::Node
{
public:
  explicit SentryControllerComponent(const rclcpp::NodeOptions & options);

private:
  rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr subscription_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  int cooldown_sec_;
  Posture current_posture_ = Posture::MOVE;
  bool has_switched_ = false;
  int last_switch_time_sec_ = 0;
  bool has_valid_request_ = false;
  int last_valid_time_sec_ = 0;

  void msg_callback(
    const std_msgs::msg::Int32MultiArray::SharedPtr msg);
};

}  // namespace RM2027
