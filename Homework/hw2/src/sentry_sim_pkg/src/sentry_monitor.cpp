#include "sentry_sim_pkg/sentry_monitor.hpp"

#include <sstream>
#include <string>

namespace RM2027 {

SentryMonitor::SentryMonitor() : Node("sentry_monitor") {
  sub_ = create_subscription<std_msgs::msg::String>(
      "/sentry/result", 10, [this](const std_msgs::msg::String& msg) { onResult(msg); });
}

void SentryMonitor::onResult(const std_msgs::msg::String& msg) {
  std::istringstream ss(msg.data);
  std::string res, posture, extra;
  ss >> res >> posture;

  bool good = res == "ACCEPTED" || res == "REJECTED_COOLDOWN" || res == "REJECTED_SAME_MODE";
  if (posture != "MOVE" && posture != "ATTACK" && posture != "DEFENSE") good = false;
  if (ss >> extra) good = false;
  if (!good) {
    RCLCPP_WARN(get_logger(), "can't read this: '%s'", msg.data.c_str());
    return;
  }

  RCLCPP_INFO(get_logger(), "%s, now %s", res.c_str(), posture.c_str());
  if (res == "ACCEPTED")
    ok_++;
  else
    reject_++;

  if (ok_ + reject_ == 6) {
    RCLCPP_INFO(get_logger(), "last 6: 成功 %d / 拒绝 %d", ok_, reject_);
    ok_ = 0;
    reject_ = 0;
  }
}

}  // namespace RM2027

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RM2027::SentryMonitor>());
  rclcpp::shutdown();
  return 0;
}
