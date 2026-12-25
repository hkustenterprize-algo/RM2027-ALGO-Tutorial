#include "sentry_tf_pkg/gimbal_tracker.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include <Eigen/src/Core/Matrix.h>
#include <Eigen/src/Geometry/AngleAxis.h>
#include <chrono>
#include <cmath>
#include <memory>
#include <rclcpp/executors.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_broadcaster.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace RM2027 {
GimbalTracker::GimbalTracker() : rclcpp::Node("gimbal_tracker"), start_(now()) {
  broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  publisher_ =
      create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ =
      std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, false);

  publish_timer_ = create_wall_timer(std::chrono::milliseconds(50),
                                     [this]() { publish_joint_state(); });

  in_world_subscription_ =
      create_subscription<geometry_msgs::msg::PointStamped>(
          "/armor/in_world", 10,
          [this](const geometry_msgs::msg::PointStamped &point) {
            try {
              auto tf = tf_buffer_->lookupTransform("world", "base_link",
                                                    tf2::TimePointZero);
              Eigen::Isometry3d T_world_base = tf2::transformToEigen(tf);
              auto p = point.point;
              Eigen::Vector3d p_world(p.x, p.y, p.z);
              Eigen::Vector3d p_base = T_world_base.inverse() * p_world;
              double yaw = atan2(p_base.y(), p_base.x());
              Eigen::Vector3d p_pitch =
                  Eigen::AngleAxisd(-yaw, Eigen::Vector3d(0, 0, 1)) * p_base -
                  Eigen::Vector3d(0.5, 0.0, 0.0) -
                  Eigen::Vector3d(-0.1, 0.0, 0.1);
              ;
              double pitch = atan2(p_pitch.z(), p_pitch.x()) -
                             asin(0.05 / std::hypot(p_pitch.z(), p_pitch.x()));
              constexpr double kPitchLimit = M_PI / 6;
              const double small_pitch =
                  std::clamp(-pitch, -kPitchLimit, kPitchLimit);

              position = {yaw, 0, small_pitch};

            } catch (const tf2::TransformException &e) {
              RCLCPP_WARN(get_logger(), "transform error");
            }
          });
}

void GimbalTracker::publish_joint_state() {
  const auto stamp = now();
  const double t = (stamp - start_).seconds();
  sensor_msgs::msg::JointState state;
  state.header.stamp = stamp;
  state.name = {"main_gimbal_joint", "small_yaw_joint", "small_pitch_joint"};

  state.position = position;

  publisher_->publish(state);
  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = stamp;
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
  auto node = std::make_shared<RM2027::GimbalTracker>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}