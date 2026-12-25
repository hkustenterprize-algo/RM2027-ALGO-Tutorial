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
        rclcpp::Time start_time_;
        rclcpp::TimerBase::SharedPtr timer_;
        std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
        rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr publisher_;
        void timerCallback();
        
    };
}