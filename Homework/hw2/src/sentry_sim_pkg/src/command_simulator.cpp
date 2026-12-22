#include "sentry_sim_pkg/command_simulator.hpp"
#include <rclcpp/node.hpp>

namespace RM2027 {
CommandSimulator::CommandSimulator() : rclcpp::Node("command_simulator") {
  publish_period_ms_ = declare_parameter("publish_period_ms", 2000);
}
} // namespace RM2027

int main() { return 0; }