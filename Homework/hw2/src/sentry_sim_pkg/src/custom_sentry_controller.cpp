#include <functional>
#include <memory>
#include <string>

#include "sentry_sim_pkg/custom_sentry_controller.hpp"

namespace RM2027
{

CustomSentryController::CustomSentryController()
: Node("custom_sentry_controller")
{
  publisher_ = create_publisher<std_msgs::msg::String>(
    "/sentry/result", 10);

  cooldown_sec_ = declare_parameter<int>("cooldown_sec", 5);

  subscription_ =
    create_subscription<sentry_sim_interfaces::msg::PostureRequest>(
      "/sentry/custom_request", 10,
      std::bind(
        &CustomSentryController::msg_callback,
        this,
        std::placeholders::_1));
}

void CustomSentryController::msg_callback(
  const sentry_sim_interfaces::msg::PostureRequest::SharedPtr msg)
{
  int sim_time_sec = msg->time_sec;
  int posture_num = msg->posture;

  if (sim_time_sec < 0) {
    RCLCPP_WARN(
      get_logger(), "无效请求：模拟时间 %d 不能为负数", sim_time_sec);
    return;
  }

  if (has_valid_request_ &&
      sim_time_sec < last_valid_time_sec_)
  {
    RCLCPP_WARN(
      get_logger(),
      "无效请求：模拟时间 %d 早于上一条有效请求 %d",
      sim_time_sec, last_valid_time_sec_);
    return;
  }

  if (posture_num < 0 || posture_num > 2) {
    RCLCPP_WARN(
      get_logger(),
      "无效请求：姿态编号 %d 必须是 0、1 或 2",
      posture_num);
    return;
  }

  has_valid_request_ = true;
  last_valid_time_sec_ = sim_time_sec;

  std::string result_str;

  if (posture_num == current_posture_) {
    result_str = "REJECTED_SAME_MODE";
  } else if (
    has_switched_ &&
    sim_time_sec - last_switch_time_sec_ < cooldown_sec_)
  {
    result_str = "REJECTED_COOLDOWN";
  } else {
    result_str = "ACCEPTED";
    current_posture_ = posture_num;
    last_switch_time_sec_ = sim_time_sec;
    has_switched_ = true;
  }

  const char * posture_names[3] = {
    "MOVE", "ATTACK", "DEFENSE"};

  std::string current_str =
    posture_names[current_posture_];

  auto message = std_msgs::msg::String();
  message.data = result_str + " " + current_str;
  publisher_->publish(message);

  RCLCPP_INFO(
    get_logger(),
    "接收：模拟时间=%d秒，目标姿态=%s，结果=%s，当前姿态=%s",
    sim_time_sec,
    posture_names[posture_num],
    result_str.c_str(),
    current_str.c_str());
}

} 

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node =
    std::make_shared<RM2027::CustomSentryController>();

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}