#include "sentry_sim_pkg/sentry_controller.hpp"

namespace RM2027 {

SentryController::SentryController() : Node("sentry_controller") {
  sentry_.cooldown = declare_parameter<int>("cooldown_sec", 5);
  pub_ = create_publisher<std_msgs::msg::String>("/sentry/result", 10);
  sub_ = create_subscription<std_msgs::msg::Int32MultiArray>(
      "/sentry/request", 10, [this](const std_msgs::msg::Int32MultiArray& msg) { onRequest(msg); });
}

void SentryController::onRequest(const std_msgs::msg::Int32MultiArray& msg) {
  if (msg.data.size() != 2) {
    RCLCPP_WARN(get_logger(), "need 2 numbers, got %zu", msg.data.size());
    return;
  }
  int t = msg.data[0];
  int p = msg.data[1];
  if (!sentry_.valid(t, p)) {
    RCLCPP_WARN(get_logger(), "bad request t=%d posture=%d, last t=%d", t, p, sentry_.last_req);
    return;
  }

  Posture target = static_cast<Posture>(p);
  SwitchResult res = sentry_.trySwitch(t, target);

  std_msgs::msg::String out;
  out.data = resultName(res) + " " + postureName(sentry_.cur);
  pub_->publish(out);
  RCLCPP_INFO(get_logger(), "t=%d want %s: %s", t, postureName(target).c_str(), out.data.c_str());
}

}  // namespace RM2027

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RM2027::SentryController>());
  rclcpp::shutdown();
  return 0;
}
