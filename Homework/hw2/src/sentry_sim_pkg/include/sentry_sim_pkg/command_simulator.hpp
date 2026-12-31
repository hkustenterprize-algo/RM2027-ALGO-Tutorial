#pragma once
#include "rclcpp/rclcpp.hpp"
#include "sentry_sim_pkg/commands.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"

namespace RM2027 {

class CommandSimulator : public rclcpp::Node {
 public:
  CommandSimulator();

 private:
  void sendNext();

  rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  CmdList cmds_;
};

}  // namespace RM2027
