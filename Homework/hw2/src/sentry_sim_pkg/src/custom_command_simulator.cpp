#include "sentry_sim_pkg/custom_command_simulator.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sentry_sim_pkg/sentry_state.hpp"
#include <chrono>
#include <cstdint>
#include <memory>
#include <rclcpp_components/register_node_macro.hpp>
#include <string>

namespace RM2027 {

CustomCommandSimulatorComponent::CustomCommandSimulatorComponent(
    const rclcpp::NodeOptions &options)
    : rclcpp::Node("custom_command_simulator", options) {
  publisher_ = create_publisher<sentry_sim_interfaces::msg::PostureRequest>(
      "/sentry/custom_request", 10);

  publish_period_ms_ = declare_parameter("publish_period_ms", 2000);

  timer_ = create_wall_timer(
      std::chrono::milliseconds(publish_period_ms_),

      [this]() {
        int time = sim_time + timeslots[idx];
        auto data = sentry_sim_interfaces::msg::PostureRequest();
        Posture request = requests[idx];
        data.time_sec = time;
        data.posture = static_cast<int>(request);

        publisher_->publish(data);
        RCLCPP_INFO(get_logger(), "Simulation Time: %d, Target Posture: %s",
                    time, postureToString(request).c_str());
        idx++;
        if (idx == 6) {
          idx = 0;
          sim_time += 20;
        }
      });
}
} // namespace RM2027

// int main(int argc, char **argv) {
//   rclcpp::init(argc, argv);
//   auto cmd_sim = std::make_shared<RM2027::CommandSimulator>();
//   rclcpp::spin(cmd_sim);
//   return 0;
// }
RCLCPP_COMPONENTS_REGISTER_NODE(RM2027::CustomCommandSimulatorComponent);