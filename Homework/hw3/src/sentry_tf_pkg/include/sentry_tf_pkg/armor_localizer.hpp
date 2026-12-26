#pragma once

#include <chrono>
#include <cmath>
#include <memory>

#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/time.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <tf2/exceptions.hpp>

#include <Eigen/Geometry>
#include <tf2_eigen/tf2_eigen.hpp>
#include <visualization_msgs/msg/marker.hpp>


namespace RM2027
{

class ArmorLocalizer : public rclcpp::Node
{
public:
    ArmorLocalizer();

private:
    std::unique_ptr<tf2_ros::Buffer> buffer_;
    std::unique_ptr<tf2_ros::TransformListener> listener_;
    rclcpp::TimerBase::SharedPtr timer_;

    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr armor_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_subscription_;

    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr in_world_publisher_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_publisher_;

    sensor_msgs::msg::JointState::SharedPtr current_joint_state_;
    sensor_msgs::msg::JointState::SharedPtr last_joint_state_;

    Eigen::Isometry3d T_base_cam_manual_;
    Eigen::Isometry3d T_base_cam_tf_;

    void jointCallback(sensor_msgs::msg::JointState::SharedPtr msg);

    void lookupTransform(geometry_msgs::msg::PointStamped::SharedPtr msg);
    
    void verifyFK();

    bool computeFK();    

    // struct JointSample
    // {
    //     rclcpp::Time stamp;
    //     double main_angle;
    //     double yaw_angle;
    //     double pitch_angle;
    // };
    
    // JointSample last_sample_;
};


}