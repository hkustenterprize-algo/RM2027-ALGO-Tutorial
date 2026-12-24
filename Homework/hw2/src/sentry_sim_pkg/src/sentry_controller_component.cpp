#include <string>
#include <functional>
#include <rclcpp_components/register_node_macro.hpp>
#include "sentry_sim_pkg/sentry_controller.hpp"

namespace RM2027
{

SentryControllerComponent::SentryControllerComponent
(const rclcpp::NodeOptions & options) : Node("sentry_controller", options) 
{
  publisher_ = create_publisher<std_msgs::msg::String>("/sentry/result", 10);

  cooldown_sec_ = declare_parameter<int>("cooldown_sec", 5);

  subscription_ = create_subscription<std_msgs::msg::Int32MultiArray>(
      "/sentry/request", 10, 
      std::bind(&SentryControllerComponent::msg_callback, this, std::placeholders::_1)
  );
}

  void SentryControllerComponent::msg_callback(const std_msgs::msg::Int32MultiArray::SharedPtr msg) 
  {
    if (msg->data.size() != 2) {
        RCLCPP_WARN(get_logger(), "无效请求：data 必须恰好包含 2 个整数");
        return;
      }
      int sim_time_sec = msg->data[0];
      int posture_num = msg->data[1];

      if (sim_time_sec < 0) {
        RCLCPP_WARN(get_logger(), "无效请求：模拟时间 %d 不能为负数", sim_time_sec);
        return;
      }
      if (has_valid_request_ && sim_time_sec < last_valid_time_sec_) {
        RCLCPP_WARN(
          get_logger(), "无效请求：模拟时间 %d 早于上一条有效请求 %d",
          sim_time_sec, last_valid_time_sec_);
        return;
      }
      if (posture_num < 0 || posture_num > 2) {
        RCLCPP_WARN(get_logger(), "无效请求：姿态编号 %d 必须是 0、1 或 2", posture_num);
        return;
      }

      has_valid_request_ = true;
      last_valid_time_sec_ = sim_time_sec;

      Posture target = static_cast<Posture>(posture_num);
      SwitchResult result;

      if (target == current_posture_) {
        result = SwitchResult::REJECTED_SAME_MODE;
      } else if (has_switched_ && sim_time_sec - last_switch_time_sec_ < cooldown_sec_) {
        result = SwitchResult::REJECTED_COOLDOWN;
      } else {
        result = SwitchResult::ACCEPTED;
        current_posture_ = target;
        last_switch_time_sec_ = sim_time_sec;
        has_switched_ = true;
      }

      const char * posture_names[3] = {"MOVE", "ATTACK", "DEFENSE"};
      const char * result_names[3] = {
        "ACCEPTED", "REJECTED_COOLDOWN", "REJECTED_SAME_MODE"};

      std::string result_str = result_names[static_cast<int>(result)];
      std::string current_str = posture_names[static_cast<int>(current_posture_)];

      auto message = std_msgs::msg::String();
      message.data = result_str + " " + current_str;
      publisher_->publish(message);

      RCLCPP_INFO(
        get_logger(), "接收：模拟时间=%d秒，目标姿态=%s，结果=%s，当前姿态=%s",
        sim_time_sec, posture_names[posture_num],
        result_str.c_str(), current_str.c_str());
    }
  }


RCLCPP_COMPONENTS_REGISTER_NODE(RM2027::SentryControllerComponent)
// int main(int argc, char ** argv)
// {
//   rclcpp::init(argc, argv);
//   auto node = std::make_shared<RM2027::SentryController>();
//   rclcpp::spin(node);
//   return 0;
// }
