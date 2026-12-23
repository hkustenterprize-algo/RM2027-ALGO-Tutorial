#include "sentry_sim_pkg/command_simulator.hpp"
#include "rclcpp/rclcpp.hpp"
#include <chrono>
#include <memory>
#include <rclcpp/parameter.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <string>
#include <vector>

namespace RM2027 {

auto CommandSimulatorComponent::create_timer(int period) {
  return create_wall_timer(
      std::chrono::milliseconds(period),

      [this]() {
        int time = sim_time + timeslots[idx];
        auto package = std_msgs::msg::Int32MultiArray();
        Posture request = requests[idx];
        package.data = {time, static_cast<int>(request)};
        publisher_->publish(package);
        RCLCPP_INFO(get_logger(), "Simulation Time: %d, Target Posture: %s",
                    time, postureToString(request).c_str());
        idx++;
        if (idx == 6) {
          sim_time += 20;
          idx = 0;
        }
      });
}

CommandSimulatorComponent::CommandSimulatorComponent(
    const rclcpp::NodeOptions &options)
    : rclcpp::Node("command_simulator", options) {
  publisher_ =
      create_publisher<std_msgs::msg::Int32MultiArray>("/sentry/request", 10);

  publish_period_ms_ = declare_parameter("publish_period_ms", 2000);

  timer_ = create_timer(publish_period_ms_);

  post_set_parameters_callback = this->add_post_set_parameters_callback(
      [this](std::vector<rclcpp::Parameter> parameters) {
        for (auto &param : parameters) {
          if (param.get_name() == "publish_period_ms") {
            publish_period_ms_ = param.get_value<int>();
            timer_->cancel();
            timer_ = create_timer(publish_period_ms_);
          }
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
RCLCPP_COMPONENTS_REGISTER_NODE(RM2027::CommandSimulatorComponent);