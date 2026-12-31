#include "sentry_tf_pkg/sentry_motion_node.hpp"

#include <chrono>
#include <cmath>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

namespace RM2027
{

SentryMotionNode::SentryMotionNode()
: Node("sentry_motion_node"), start_(now())
{
  br_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
  timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() { update(); });
}

void SentryMotionNode::update()
{
  auto stamp = now();
  double t = (stamp - start_).seconds();

  geometry_msgs::msg::TransformStamped tf;
  tf.header.stamp = stamp;
  tf.header.frame_id = "world";
  tf.child_frame_id = "base_link";
  tf.transform.translation.x = 0.8 * std::cos(0.3 * t);
  tf.transform.translation.y = 0.8 * std::sin(0.3 * t);
  tf.transform.translation.z = 0.2;
  Eigen::Quaterniond q(Eigen::AngleAxisd(0.2 * t, Eigen::Vector3d::UnitZ()));
  tf.transform.rotation = tf2::toMsg(q);
  br_->sendTransform(tf);

  sensor_msgs::msg::JointState js;
  js.header.stamp = stamp;
  js.name = {"main_gimbal_joint", "small_yaw_joint", "small_pitch_joint"};
  js.position = {0.5 * t, 0.35 * std::sin(1.5 * t), 0.25 * std::sin(2.0 * t)};
  joint_pub_->publish(js);
}

}  // namespace RM2027

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RM2027::SentryMotionNode>());
  rclcpp::shutdown();
  return 0;
}
