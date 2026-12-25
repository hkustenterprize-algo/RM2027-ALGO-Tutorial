#pragma once
#include "Eigen/Dense"
#include "Eigen/Geometry"
#include "rclcpp/rclcpp.hpp"
#include <memory>
#include <rclcpp/time.hpp>
#include <rclcpp/timer.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace RM2027 {
class SentryMotion : public rclcpp::Node {
public:
  SentryMotion();

private:
  void publish_joint_state();
  rclcpp::Time start_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;

  rclcpp::TimerBase::SharedPtr publish_timer_;
};
} // namespace RM2027