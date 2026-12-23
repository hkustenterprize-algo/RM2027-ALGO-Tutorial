#include "sentry_sim_pkg/sentry_controller.hpp"
#include "sentry_sim_pkg/sentry_state.hpp"
#include <chrono>
#include <rclcpp/logging.hpp>

namespace RM2027 {
SentryController::SentryController() : rclcpp::Node("sentry_controller") {
  cooldown_sec_ = declare_parameter("cooldown_sec", 5);

  publisher_ = create_publisher<std_msgs::msg::String>("/sentry/result", 10);

  subscription_ = create_subscription<std_msgs::msg::Int32MultiArray>(
      "/sentry/request", 10, [this](std_msgs::msg::Int32MultiArray package) {
        auto data = package.data;
        if (data.size() == 2) {
          int time_s = data[0];
          int posture_id = data[1];
          SwitchResult result = switchPosture(time_s, posture_id);
          switch (result) {
          case SwitchResult::INVALID_POSTURE:
            RCLCPP_WARN(get_logger(), "Invalid posture: %d", posture_id);
            break;
          case SwitchResult::INVALID_TIME:
            RCLCPP_WARN(get_logger(), "Invalid time: %d. Last success time: %d",
                        time_s, last_valid_s);
            break;
          default:
            Posture target = static_cast<Posture>(posture_id);

            if (result != SwitchResult::INVALID_TIME) {
              auto msg = std_msgs::msg::String();
              msg.data =
                  resultToString(result) + " " + postureToString(posture_);

              publisher_->publish(msg);
              RCLCPP_INFO(get_logger(),
                          "Simulation time: %d, Target posture: %s, Result: %s",
                          time_s, postureToString(target).c_str(),
                          resultToString(result).c_str());
            }
          }
        } else
          RCLCPP_WARN(get_logger(), "Invalid data length: %lu", data.size());
      });
}

} // namespace RM2027

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto sentry_controller = std::make_shared<RM2027::SentryController>();
  rclcpp::spin(sentry_controller);
  return 0;
}