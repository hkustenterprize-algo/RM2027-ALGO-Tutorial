#include <chrono>  // 提供定时器需要的时间间隔类型
#include <memory>  // 提供 std::make_shared
#include <rclcpp_components/register_node_macro.hpp>
#include "sentry_sim_pkg/command_simulator.hpp"

namespace RM2027
{

CommandSimulatorComponent::CommandSimulatorComponent
(const rclcpp::NodeOptions & options): Node("command_simulator",options) 
{
  publisher_ = create_publisher<std_msgs::msg::Int32MultiArray>("/sentry/request", 10);

  publish_period_ms_ = declare_parameter<int>("publish_period_ms", 2000);

  timer_ = create_wall_timer(
    std::chrono::milliseconds(publish_period_ms_),
    [this]() {
      const int sim_times[6] = {0, 3, 5, 9, 10, 15};
      const int postures[6] = {1, 2, 2, 0, 0, 2};
      const char * posture_names[3] = {"MOVE", "ATTACK", "DEFENSE"};

      auto message = std_msgs::msg::Int32MultiArray();
      int sim_time_sec = sim_times[index_] + round_offset_sec_;
      message.data = {sim_time_sec, postures[index_]};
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

RCLCPP_COMPONENTS_REGISTER_NODE(RM2027::CommandSimulatorComponent)

// int main(int argc, char **argv)
// {
//   rclcpp::init(argc, argv)
//   auto node = std::make_shared<RM2027::CommandSimulator>();
//   rclcpp::spin(node);
//   return 0;
// }
