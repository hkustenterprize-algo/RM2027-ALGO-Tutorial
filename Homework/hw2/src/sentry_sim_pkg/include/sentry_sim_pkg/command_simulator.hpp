#pragma once
#include "rclcpp/rclcpp.hpp"
#include "sentry_state.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include <rclcpp/node_options.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp/timer.hpp>

namespace RM2027 {
class CommandSimulatorComponent : public rclcpp::Node {
public:
  CommandSimulatorComponent(const rclcpp::NodeOptions &);

private:
  auto create_timer(int period);
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr publisher_;

  rclcpp::node_interfaces::PostSetParametersCallbackHandle::SharedPtr
      post_set_parameters_callback;
  int publish_period_ms_;
  int sim_time = 0;
  int idx = 0;
  int timeslots[6] = {0, 3, 5, 9, 10, 15};
  Posture requests[6] = {
      Posture::ATTACK, Posture::DEFENSE, Posture::DEFENSE,
      Posture::MOVE,   Posture::MOVE,    Posture::DEFENSE,
  };
};

} // namespace RM2027