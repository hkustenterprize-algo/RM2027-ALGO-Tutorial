#include "sentry_sim_pkg/sentry_monitor.hpp"

#include <sstream>
#include <string>

namespace RM2027
{
SentryMonitor::SentryMonitor()
: Node("sentry_monitor"), accepted_count_(0), rejected_count_(0)
{
  subscription_ = this->create_subscription<std_msgs::msg::String>(
    "/sentry/result",
    10,
    std::bind(&SentryMonitor::result_callback, this, std::placeholders::_1));
}

bool SentryMonitor::is_valid_result(const std::string & s)
{
  return s == "ACCEPTED" ||
         s == "REJECTED_COOLDOWN" ||
         s == "REJECTED_SAME_MODE";
}

bool SentryMonitor::is_valid_posture(const std::string & s)
{
  return s == "MOVE" || s == "ATTACK" || s == "DEFENSE";
}

void SentryMonitor::result_callback(const std_msgs::msg::String::SharedPtr msg)
{
  //1. 解析：必须恰好两个字段，且无多余内容
  std::istringstream iss(msg->data);
  std::string result_str;
  std::string posture_str;
  std::string extra;

  if (!(iss >> result_str >> posture_str) || (iss >> extra)) {
    RCLCPP_WARN(
      this->get_logger(),
      "收到无法识别的结果消息（字段数量不符）: \"%s\"",
      msg->data.c_str());
    return;
  }

  if (!is_valid_result(result_str) || !is_valid_posture(posture_str)) {
    RCLCPP_WARN(
      this->get_logger(),
      "收到无法识别的结果消息（内容非法）: \"%s\"",
      msg->data.c_str());
    return;
  }

  //2. 打印可识别结果
  RCLCPP_INFO(
    this->get_logger(),
    "监控结果: %s %s",
    result_str.c_str(), posture_str.c_str());

  //3. 计数
  if (result_str == "ACCEPTED") {
    ++accepted_count_;
  } else {
    ++rejected_count_;
  }

  //4. 每满 6 条打印一批并清零
  const int total = accepted_count_ + rejected_count_;
  if (total >= kBatchSize) {
    RCLCPP_INFO(
      this->get_logger(),
      "本批统计（共 %d 条）: 成功 %d / 拒绝 %d",
      total, accepted_count_, rejected_count_);
    accepted_count_ = 0;
    rejected_count_ = 0;
  }
}
}  // namespace RM2027

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<RM2027::SentryMonitor>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}