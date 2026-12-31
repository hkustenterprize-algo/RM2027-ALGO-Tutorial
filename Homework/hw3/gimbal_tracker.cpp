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
  constexpr double kSmallYawLimit = 0.610865;
  constexpr double kPitchLimit = 0.523599;
  constexpr double kPi = 3.14159265358979323846;
  constexpr double kSmallYawSoftLimit = 0.6;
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
      
      double alpha = std::atan2(p_base.y(), p_base.x());

      while (alpha - alpha_cont_ > kPi) {
        alpha -= 2.0 * kPi;
      }
      while (alpha - alpha_cont_ < -kPi) {
        alpha += 2.0 * kPi;
      }
      alpha_cont_ = alpha;

      const double dt = 0.05;  
      const double tau = 2.0;  
      alpha_slow_ += (alpha_cont_ - alpha_slow_) * dt / tau;

      double q_small = alpha_cont_ - alpha_slow_;
      q_small = std::max(
        -kSmallYawLimit, std::min(kSmallYawLimit, q_small));

      double q_main = 0.0;
      double q_pitch = 0.0;

      solveGimbal(p_base, alpha_cont_, q_small, q_main, q_pitch);

      // while (q_main - main_angle_ > kPi) {
      //   q_main -= 2.0 * kPi;
      // }
      // while (q_main - main_angle_ < -kPi) {
      //   q_main += 2.0 * kPi;
      // }
      main_angle_ = q_main;
      small_yaw_angle_ = q_small;
      pitch_angle_ = q_pitch;

      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "追踪目标 base=(%.2f, %.2f, %.2f), main=%.3f, small_yaw=%.3f, pitch=%.3f",
        p_base.x(), p_base.y(), p_base.z(),
        main_angle_, small_yaw_angle_, pitch_angle_);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 3000,
        "等待 TF world -> base_link: %s", ex.what());
    }
  }

  sensor_msgs::msg::JointState state;
  state.header.stamp = now();
  state.name = {"main_gimbal_joint", "small_yaw_joint", "small_pitch_joint"};
  state.position = {main_angle_, small_yaw_angle_, pitch_angle_};
  joint_publisher_->publish(state);
}

void GimbalTracker::solveGimbal(
  const Eigen::Vector3d & p_base,
  double alpha,
  double q_small,
  double & q_main,
  double & q_pitch)
{
  const double r = std::hypot(p_base.x(), p_base.y());

  const double ratio = std::max(
    -1.0, std::min(1.0, 0.5 * std::sin(q_small) / r));
  const double total_yaw = alpha + std::asin(ratio);

  q_main = total_yaw - q_small;

  const double X = r * std::cos(alpha - total_yaw)
                   - (0.5 * std::cos(q_small) - 0.1);
  const double Z = p_base.z() - 0.1;
  const double R = std::hypot(X, Z);

  double pitch = 0.0;
  if (R > 1e-6) {
    pitch = std::asin(std::min(0.05 / R, 1.0)) - std::atan2(Z, X);
  }

  q_pitch = std::max(-kPitchLimit, std::min(kPitchLimit, pitch));
}

}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RM2027::GimbalTracker>());
  rclcpp::shutdown();
  return 0;
}
