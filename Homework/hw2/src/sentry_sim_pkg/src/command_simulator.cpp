#include "sentry_sim_pkg/command_simulator.hpp"

#include <chrono>

namespace RM2027 {

CommandSimulator::CommandSimulator() : Node("command_simulator") {
  int period = declare_parameter<int>("publish_period_ms", 2000);
  pub_ = create_publisher<std_msgs::msg::Int32MultiArray>("/sentry/request", 10);
  timer_ = create_wall_timer(std::chrono::milliseconds(period), [this]() { sendNext(); });
}

void CommandSimulator::sendNext() {
  Cmd c = cmds_.next();

  std_msgs::msg::Int32MultiArray msg;
  msg.data = {c.t, static_cast<int32_t>(c.p)};
  pub_->publish(msg);
  RCLCPP_INFO(get_logger(), "send t=%d %s", c.t, postureName(c.p).c_str());
}

}  // namespace RM2027

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RM2027::CommandSimulator>());
  rclcpp::shutdown();
  return 0;
}
