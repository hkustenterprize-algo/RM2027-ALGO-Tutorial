#include "sentry_tf_pkg/sentry_motion_node.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include <chrono>
#include <cmath>
#include <memory>
#include <rclcpp/executors.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace RM2027 {
SentryMotion::SentryMotion()
    : rclcpp::Node("sentry_motion_node"), start_(now()) {
  broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  publisher_ =
      create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);

  publish_timer_ = create_wall_timer(std::chrono::milliseconds(50),
                                     [this]() { publish_joint_state(); });
}

void SentryMotion::publish_joint_state() {
  const auto time = now();
  const double t = (time - start_).seconds();
  sensor_msgs::msg::JointState state;
  state.header.stamp = time;
  state.name = {"main_gimbal_joint", "small_yaw_joint", "small_pitch_joint"};

  state.position = {0.5 * t, 0.35 * std::sin(1.5 * t),
                    0.25 * std::sin(2.0 * t)};

  publisher_->publish(state);

  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = time;
  transform.header.frame_id = "world";
  transform.child_frame_id = "base_link";
  transform.transform.translation.x = 0.8 * std::cos(0.3 * t);
  transform.transform.translation.y = 0.8 * std::sin(0.3 * t);
  transform.transform.translation.z = 0.2;
  transform.transform.rotation = tf2::toMsg(
      Eigen::Quaterniond(Eigen::AngleAxisd(0.2 * t, Eigen::Vector3d(0, 0, 1))));
  broadcaster_->sendTransform(transform);
}

} // namespace RM2027

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<RM2027::SentryMotion>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}