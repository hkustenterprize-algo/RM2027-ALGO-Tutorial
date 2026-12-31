#pragma once
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

namespace RM2027
{

class SentryMotionNode : public rclcpp::Node
{
public:
  SentryMotionNode();

private:
  void update();

  rclcpp::Time start_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> br_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace RM2027
