#include "sentry_tf_pkg/sentry_motion_node.hpp"

#include <chrono>
#include <cmath>
#include <memory>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
namespace RM2027
{
  SentryMotionNode::SentryMotionNode() : 
  Node("sentry_motion_node"), start_time_(this->now())
  {
    publish_joint_states_ = declare_parameter<bool>("publish_joint_states", true);

    broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    timer_ = create_wall_timer(std::chrono::milliseconds(publish_period_ms_), 
            [this]() { PublishTransform(); });

    publisher_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
  
    publish_period_ms_ = declare_parameter<int>("publish_period_ms", 50);
  }
          
  void SentryMotionNode::PublishTransform()
  {
    const auto stamp = this->now();
    const double t = (stamp - start_time_).seconds();

    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = stamp;

    transform.header.frame_id = "world";
    transform.child_frame_id = "base_link";

    transform.transform.translation.x = 0.8 * std::cos(0.3 * t);
    transform.transform.translation.y = 0.8 * std::sin(0.3 * t);
    transform.transform.translation.z = 0.2;

    Eigen::AngleAxisd angle_axis(0.2 * t, Eigen::Vector3d::UnitZ());
    Eigen::Matrix3d rotation_matrix = angle_axis.toRotationMatrix();
    Eigen::Quaterniond quaternion(rotation_matrix);
    transform.transform.rotation = tf2::toMsg(quaternion);

    broadcaster_->sendTransform(transform);

    if(publish_joint_states_)
    {
      sensor_msgs::msg::JointState state;
      state.header.stamp = stamp;
      state.name = {"main_gimbal_joint", "small_yaw_joint", "small_pitch_joint"};
      state.position = {0.5 * t, 0.35 * std::sin(1.5 * t), 0.25 * std::sin(2.0 * t)};
      publisher_->publish(state);
    }
  }    
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RM2027::SentryMotionNode>());
  rclcpp::shutdown();
  return 0;
}