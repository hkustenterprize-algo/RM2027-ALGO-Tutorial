#pragma once

#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <chrono>
#include <cmath>
#include <functional>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
namespace RM2027
{
    class sentry_motion_node: public rclcpp::Node
    {
        public:
            explicit sentry_motion_node();
            void publish_callback();
            void tf_publish(const rclcpp::Time now,const double duration);
            void joint_sta_publish(const rclcpp::Time now,const double duration);
        private:
            rclcpp::Time start_time_;
            std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
            rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_publisher_;
            rclcpp::TimerBase::SharedPtr timer_;
    };
}