#pragma once

#include <chrono>
#include <cmath>
#include <memory>

#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <Eigen/Geometry>
#include <tf2_eigen/tf2_eigen.hpp>

namespace RM2027
{


class SentryMotionNode : public rclcpp::Node
{
    public:
        SentryMotionNode();

    private:
        rclcpp::Time motion_start_time_;
        std::unique_ptr<tf2_ros::TransformBroadcaster> motion_broadcaster_;
        rclcpp::TimerBase::SharedPtr motion_timer_;

        rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_publisher_;

        void chassisTF(const rclcpp::Time &now, double t);
        
        void publishJoint(const rclcpp::Time &now, double t);

};


}