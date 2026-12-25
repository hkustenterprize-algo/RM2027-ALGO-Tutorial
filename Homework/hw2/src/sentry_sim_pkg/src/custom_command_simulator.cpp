#include <chrono>
#include <memory>

#include "sentry_sim_pkg/custom_command_simulator.hpp"

namespace RM2027
{

CustomCommandSimulator::CustomCommandSimulator()
: Node("custom_command_simulator")
{
  publisher_ =
    create_publisher<sentry_sim_interfaces::msg::PostureRequest>(
      "/sentry/custom_request", 10);

  publish_period_ms_ =
    declare_parameter<int>("publish_period_ms", 2000);

  timer_ = create_wall_timer(
    std::chrono::milliseconds(publish_period_ms_),
    [this]() {
      const int sim_times[6] = {0, 3, 5, 9, 10, 15};
      const int postures[6] = {1, 2, 2, 0, 0, 2};
      const char * posture_names[3] = {"MOVE", "ATTACK", "DEFENSE"};

      int sim_time_sec = sim_times[index_] + round_offset_sec_;

      auto message =
        sentry_sim_interfaces::msg::PostureRequest();
      message.time_sec = sim_time_sec;
      message.posture = postures[index_];

      publisher_->publish(message);

      RCLCPP_INFO(
        get_logger(), "模拟时间=%d秒，目标姿态=%s",
        sim_time_sec, posture_names[postures[index_]]);

      index_++;
      if (index_ == 6) {
        index_ = 0;
        round_offset_sec_ += 20;
      }
    });
}

} 

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node =
    std::make_shared<RM2027::CustomCommandSimulator>();

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}