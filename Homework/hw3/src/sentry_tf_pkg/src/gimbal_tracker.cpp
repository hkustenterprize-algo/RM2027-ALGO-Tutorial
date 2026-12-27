#include "sentry_tf_pkg/gimbal_tracker.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

namespace RM2027
{

namespace
{
constexpr double kPitchLimit = 0.523599;

} 

GimbalTracker::GimbalTracker() : Node("gimbal_tracker")
{
  buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  listener_ = std::make_unique<tf2_ros::TransformListener>(*buffer_, this, false);

  target_subscription_ = create_subscription<geometry_msgs::msg::PointStamped>(
    "/armor/in_world", 10,
    [this](const geometry_msgs::msg::PointStamped::SharedPtr msg) { targetCallback(msg); });
  joint_publisher_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);

  timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() { updateGimbal(); });
}

void GimbalTracker::targetCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  target_world_ = Eigen::Vector3d(msg->point.x, msg->point.y, msg->point.z);
  has_target_ = true;
}

void GimbalTracker::updateGimbal()
{
  if (has_target_) {
    try {
      const auto transform = buffer_->lookupTransform(
        "world", "base_link", tf2::TimePointZero);
      const Eigen::Isometry3d T_world_base = tf2::transformToEigen(transform);
      const Eigen::Vector3d p_base = T_world_base.inverse() * target_world_;

      const double r = std::hypot(p_base.x(), p_base.y());
      main_angle_ = std::atan2(p_base.y(), p_base.x());

      const double A = r - 0.4;
      const double B = p_base.z() - 0.1;
      const double R = std::hypot(A, B);
      double pitch = 0.0;
      if (R > 1e-6) {
        pitch = std::asin(std::min(0.05 / R, 1.0)) - std::atan2(B, A);
      }
      pitch_angle_ = std::max(-kPitchLimit, std::min(kPitchLimit, pitch));
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000,
        "等待 TF world -> base_link: %s", ex.what());
    }
  }

  sensor_msgs::msg::JointState state;
  state.header.stamp = now();
  state.name = {"main_gimbal_joint", "small_yaw_joint", "small_pitch_joint"};
  state.position = {main_angle_, 0.0, pitch_angle_};
  joint_publisher_->publish(state);
}

}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RM2027::GimbalTracker>());
  rclcpp::shutdown();
  return 0;
}
