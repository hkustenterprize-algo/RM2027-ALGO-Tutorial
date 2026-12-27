#ifndef SENTRY_SIM_PKG__SENTRY_CONTROLLER_HPP_
#define SENTRY_SIM_PKG__SENTRY_CONTROLLER_HPP_

#include <cstdint>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "posture.hpp"

namespace RM2027
{
class SentryController : public rclcpp::Node
{
public:
  SentryController();

private:
  void request_callback(const std_msgs::msg::Int32MultiArray::SharedPtr msg);

  static const char * posture_to_string(Posture posture);
  static const char * result_to_string(SwitchResult result);

  rclcpp::Subscription<std_msgs::msg::Int32MultiArray>::SharedPtr subscription_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;

  int cooldown_sec_;

  // 控制状态
  Posture current_posture_;
  bool has_switched_;
  int32_t last_switch_time_;

  // 请求校验状态
  bool has_valid_request_;
  int32_t last_request_time_;
};
}  // namespace RM2027

#endif  // SENTRY_SIM_PKG__SENTRY_CONTROLLER_HPP_