#pragma once

#include <memory>

#include <Eigen/Core>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace RM2027
{

class GimbalTracker : public rclcpp::Node
{
public:
  GimbalTracker();

private:
  void targetCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg);
  void updateGimbal();
  void solveGimbal(const Eigen::Vector3d & p_base,
                    double alpha,
                    double q_small,
                    double & q_main,
                    double & q_pitch);

  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr target_subscription_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::unique_ptr<tf2_ros::Buffer> buffer_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;

  Eigen::Vector3d target_world_ = Eigen::Vector3d(0.0, 0.0, 0.0);
  double main_angle_ = 0.0;
  double pitch_angle_ = 0.0;
  bool has_target_ = false;
  double small_yaw_angle_ = 0.0;
  double alpha_cont_ = 0.0;
  double alpha_slow_ = 0.0;
  bool alpha_initialized_ = false;
};

}