#include <sstream>
#include <string>
#include <functional>

#include "sentry_sim_pkg/sentry_monitor.hpp"

namespace RM2027
{

SentryMonitor::SentryMonitor()
: Node("sentry_monitor")  
{
  subscription_ = create_subscription<std_msgs::msg::String>(
    "/sentry/result", 10,
    std::bind(&SentryMonitor::msg_callback, this, std::placeholders::_1));
}
  void SentryMonitor::msg_callback(const std_msgs::msg::String::SharedPtr msg) 
    {
      std::istringstream iss(msg->data);
      std::string result_str;
      std::string posture_str;
      std::string extra;

      if (!(iss >> result_str >> posture_str) || (iss >> extra)) {
        RCLCPP_WARN(get_logger(), "无法识别的结果格式：%s", msg->data.c_str());
        return;
      }

      if (result_str != "ACCEPTED" &&
        result_str != "REJECTED_COOLDOWN" &&
        result_str != "REJECTED_SAME_MODE")
      {
        RCLCPP_WARN(get_logger(), "无法识别的结果类型：%s", result_str.c_str());
        return;
      }

      if (posture_str != "MOVE" && posture_str != "ATTACK" && posture_str != "DEFENSE") {
        RCLCPP_WARN(get_logger(), "无法识别的姿态：%s", posture_str.c_str());
        return;
      }

      if (result_str == "ACCEPTED") {
        accepted_count_++;
      } else {
        rejected_count_++;
      }
      batch_count_++;

      RCLCPP_INFO(get_logger(), "收到结果：%s", msg->data.c_str());

      if (batch_count_ == 6) {
        RCLCPP_INFO(
          get_logger(), "本批统计：成功 %d 次 / 拒绝 %d 次",
          accepted_count_, rejected_count_);
        accepted_count_ = 0;
        rejected_count_ = 0;
        batch_count_ = 0;
      }
    };
}



int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<RM2027::SentryMonitor>();
  rclcpp::spin(node);
  return 0;
}
