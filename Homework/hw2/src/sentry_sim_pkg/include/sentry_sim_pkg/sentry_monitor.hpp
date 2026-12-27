#ifndef SENTRY_SIM_PKG__SENTRY_MONITOR_HPP_
#define SENTRY_SIM_PKG__SENTRY_MONITOR_HPP_

#include <cstdint>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace RM2027
{
class SentryMonitor : public rclcpp::Node
{
public:
  SentryMonitor();

private:
  void result_callback(const std_msgs::msg::String::SharedPtr msg);

  static bool is_valid_result(const std::string & s);
  static bool is_valid_posture(const std::string & s);

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;

  int accepted_count_;
  int rejected_count_;
  static constexpr int kBatchSize = 6;
};
}  // namespace RM2027

#endif  // SENTRY_SIM_PKG__SENTRY_MONITOR_HPP_