#pragma once
#include "rclcpp/rclcpp.hpp"
#include "sentry_sim_interfaces/msg/posture_request.hpp"
#include "sentry_state.hpp"
#include <rclcpp/node_options.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp/timer.hpp>

namespace RM2027 {
class CustomCommandSimulatorComponent : public rclcpp::Node {
public:
  CustomCommandSimulatorComponent(const rclcpp::NodeOptions &);

private:
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<sentry_sim_interfaces::msg::PostureRequest>::SharedPtr
      publisher_;

  int publish_period_ms_;
  int idx = 0;
  int sim_time = 0;
  int timeslots[6] = {0, 3, 5, 9, 10, 15};
  Posture requests[6] = {
      Posture::ATTACK, Posture::DEFENSE, Posture::DEFENSE,
      Posture::MOVE,   Posture::MOVE,    Posture::DEFENSE,
  };
};

} // namespace RM2027