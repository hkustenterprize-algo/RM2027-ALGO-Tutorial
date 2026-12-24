#include "sentry_sim_pkg/sentry_monitor.hpp"
#include "sentry_sim_pkg/sentry_state.hpp"
#include <memory>
#include <rclcpp/executors.hpp>
#include <rclcpp/logging.hpp>
#include <sstream>

namespace RM2027 {
SentryMonitor::SentryMonitor() : rclcpp::Node("sentry_monitor") {
  subscription_ = create_subscription<std_msgs::msg::String>(
      "/sentry/result", 10, [this](const std_msgs::msg::String &msg) {
        std::string result, posture, extra;
        std::istringstream iss(msg.data);
        iss >> result >> posture;
        if (iss >> extra)
          RCLCPP_WARN(get_logger(), "Unknown format: Extra data: %s",
                      extra.c_str());
        else if (posture != "MOVE" && posture != "ATTACK" &&
                 posture != "DEFENSE")
          RCLCPP_WARN(get_logger(), "Unknown format: Unknown posture: %s",
                      posture.c_str());
        else if (result != "ACCEPTED" && result != "REJECTED_SAME_MODE" &&
                 result != "REJECTED_COOLDOWN")
          RCLCPP_WARN(get_logger(), "Unknown format: Unknown result: %s",
                      result.c_str());
        else {
          RCLCPP_INFO(get_logger(), "%s %s", result.c_str(), posture.c_str());
          batch_cnt++;
          if (result == "ACCEPTED")
            success_cnt++;
          else
            fail_cnt++;
          if (batch_cnt == 6) {
            RCLCPP_INFO(get_logger(), "Success: %d, Fail: %d", success_cnt,
                        fail_cnt);
            batch_cnt = 0;
            success_cnt = 0;
            fail_cnt = 0;
          }
        }
      });
}
} // namespace RM2027
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto sentry_monitor = std::make_shared<RM2027::SentryMonitor>();
  rclcpp::spin(sentry_monitor);
  return 0;
}