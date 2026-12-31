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
      void PublishTransform();

      rclcpp::Time start_time_; 
      bool publish_joint_states_ = true;
      rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
      std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
      rclcpp::TimerBase::SharedPtr timer_;
    
      int publish_period_ms_;
  };

}