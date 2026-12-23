#include "sentry_sim_pkg/command_simulator.hpp"
#include "rclcpp/rclcpp.hpp"
#include <chrono>
#include <memory>
#include <rclcpp_components/register_node_macro.hpp>
#include <string>

namespace RM2027 {

CommandSimulatorComponent::CommandSimulatorComponent(
    const rclcpp::NodeOptions &options)
    : rclcpp::Node("command_simulator", options) {
  publisher_ =
      create_publisher<std_msgs::msg::Int32MultiArray>("/sentry/request", 10);

  publish_period_ms_ = declare_parameter("publish_period_ms", 2000);

  timer_ = create_wall_timer(
      std::chrono::milliseconds(publish_period_ms_),

      [this]() {
        for (int i = 0; i < 6; i++) {
          int time = sim_time + timeslots[i];
          auto package = std_msgs::msg::Int32MultiArray();
          Posture request = requests[i];
          package.data = {time, static_cast<int>(request)};
          publisher_->publish(package);
          RCLCPP_INFO(get_logger(), "Simulation Time: %d, Target Posture: %s",
                      time, postureToString(request).c_str());
        }
        sim_time += 20;
      });
}
} // namespace RM2027

// int main(int argc, char **argv) {
//   rclcpp::init(argc, argv);
//   auto cmd_sim = std::make_shared<RM2027::CommandSimulator>();
//   rclcpp::spin(cmd_sim);
//   return 0;
// }
RCLCPP_COMPONENTS_REGISTER_NODE(RM2027::CommandSimulatorComponent);