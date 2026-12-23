#include "sentry_sim_pkg/custom_sentry_controller.hpp"
#include "sentry_sim_pkg/sentry_state.hpp"
#include <chrono>
#include <rclcpp_components/register_node_macro.hpp>

namespace RM2027 {
CustomSentryControllerComponent::CustomSentryControllerComponent(
    const rclcpp::NodeOptions &options)
    : rclcpp::Node("custom_sentry_controller", options) {
  cooldown_sec_ = declare_parameter("cooldown_sec", 5);

  publisher_ = create_publisher<std_msgs::msg::String>("/sentry/result", 10);

  subscription_ =
      create_subscription<sentry_sim_interface::msg::PostureRequest>(
          "/sentry/custom_request", 10,
          [this](const sentry_sim_interface::msg::PostureRequest &data) {
            int time_s = data.time_sec;
            int posture_id = data.posture;
            SwitchResult result = switchPosture(time_s, posture_id);
            switch (result) {
            case SwitchResult::INVALID_POSTURE:
              RCLCPP_WARN(get_logger(), "Invalid posture: %d", posture_id);
              break;
            case SwitchResult::INVALID_TIME:
              RCLCPP_WARN(get_logger(),
                          "Invalid time: %d. Last success time: %d", time_s,
                          last_valid_s);
              break;
            default:
              Posture target = static_cast<Posture>(posture_id);

              if (result != SwitchResult::INVALID_TIME) {
                auto msg = std_msgs::msg::String();
                msg.data =
                    resultToString(result) + " " + postureToString(posture_);

                publisher_->publish(msg);
                RCLCPP_INFO(
                    get_logger(),
                    "Simulation time: %d, Target posture: %s, Result: %s",
                    time_s, postureToString(target).c_str(),
                    resultToString(result).c_str());
              }
            }
          });
}

} // namespace RM2027

RCLCPP_COMPONENTS_REGISTER_NODE(RM2027::CustomSentryControllerComponent);