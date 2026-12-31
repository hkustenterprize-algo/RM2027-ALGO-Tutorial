#pragma once

#include <deque>
#include <memory>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace RM2027
{
class ArmorLocalizer : public rclcpp::Node
{
  public:
    ArmorLocalizer();
        
  private:
  struct JointSample
  {
    rclcpp::Time stamp;
    double q_main;
    double q_yaw;
    double q_pitch;
  };

    void lookupTransform(const geometry_msgs::msg::PointStamped::SharedPtr msg);
    void cacheJointState(const sensor_msgs::msg::JointState::SharedPtr msg);
    void checkFK();

    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr world_publisher_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_publisher_;
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr armor_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_subscription_;
    rclcpp::TimerBase::SharedPtr fk_timer_;
       
    std::unique_ptr<tf2_ros::Buffer> buffer_;
    std::unique_ptr<tf2_ros::TransformListener> listener_;

    double q_main_ = 0.0;
    double q_yaw_ = 0.0; 
    double q_pitch_ = 0.0;
    std::deque<JointSample> joint_history_;
};

}