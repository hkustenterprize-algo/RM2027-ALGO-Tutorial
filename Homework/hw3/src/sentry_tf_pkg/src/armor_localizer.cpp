#include "sentry_tf_pkg/armor_localizer.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include <cmath>
#include <memory>
#include <rclcpp/logging.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace RM2027 {
ArmorLocalizer::ArmorLocalizer() : rclcpp::Node("armor_localizer") {
  in_world_publisher_ =
      create_publisher<geometry_msgs::msg::PointStamped>("/armor/in_world", 10);
  marker_publisher_ =
      create_publisher<visualization_msgs::msg::Marker>("/armor/marker", 10);
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ =
      std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, false);
  incamera_subscription_ =
      create_subscription<geometry_msgs::msg::PointStamped>(
          "/armor/in_camera", 10,
          [this](const geometry_msgs::msg::PointStamped &point) {
            const auto p_cam = point.point;
            try {
              const auto stamp = now();
              const auto tf = tf_buffer_->lookupTransform(
                  "world", point.header.frame_id, tf2::TimePointZero);
              Eigen::Isometry3d t = tf2::transformToEigen(tf);
              Eigen::Vector3d p_world =
                  t * Eigen::Vector3d(p_cam.x, p_cam.y, p_cam.z);

              RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                                   "p_cam: [%f %f %f] -> p_world: [%f %f %f]",
                                   p_cam.x, p_cam.y, p_cam.z, p_world.x(),
                                   p_world.y(), p_world.z());

              geometry_msgs::msg::PointStamped p;
              p.header.stamp = stamp;
              p.header.frame_id = "world";
              p.point.x = p_world.x();
              p.point.y = p_world.y();
              p.point.z = p_world.z();

              in_world_publisher_->publish(p);

              visualization_msgs::msg::Marker m;
              m.header.frame_id = "world";
              m.header.stamp = stamp;
              m.ns = "";
              m.id = 0;
              m.type = visualization_msgs::msg::Marker::SPHERE;
              m.action = visualization_msgs::msg::Marker::ADD;
              m.pose.orientation.w = 1.0;
              m.pose.position.x = p_world.x();
              m.pose.position.y = p_world.y();
              m.pose.position.z = p_world.z();
              m.scale.x = m.scale.y = m.scale.z = 0.18;
              m.color.r = 1.0f;
              m.color.g = 0.0f;
              m.color.b = 0.0f;
              m.color.a = 1.0f;
              m.lifetime = rclcpp::Duration::from_seconds(0.0);

              marker_publisher_->publish(m);

            } catch (tf2::TransformException &e) {
              RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                   "transform error: %s", e.what());
            }
            return;
          });
  joint_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10, [this](const sensor_msgs::msg::JointState &msg) {
        prev_last_state_ = last_state_;
        last_state_ = std::make_shared<sensor_msgs::msg::JointState>(msg);
      });

  timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {
    if (prev_last_state_ == nullptr)
      return;

    try {
      const auto tf = tf_buffer_->lookupTransform(
          "base_link", "camera_link", prev_last_state_->header.stamp);
      Eigen::Isometry3d T_t = tf2::transformToEigen(tf);
      auto position = prev_last_state_->position;
      Eigen::AngleAxisd base_main(position[0], Eigen::Vector3d(0, 0, 1));
      Eigen::Isometry3d T_base_main = Eigen::Isometry3d::Identity();
      T_base_main.linear() = base_main.toRotationMatrix();
      T_base_main.translation() = Eigen::Vector3d(0, 0, 0);
      Eigen::AngleAxisd main_yaw(position[1], Eigen::Vector3d(0, 0, 1));
      Eigen::Isometry3d T_main_yaw = Eigen::Isometry3d::Identity();
      T_main_yaw.linear() = main_yaw.toRotationMatrix();
      T_main_yaw.translation() = Eigen::Vector3d(0.5, 0, 0);
      Eigen::AngleAxisd yaw_pitch(position[2], Eigen::Vector3d(0, 1, 0));
      Eigen::Isometry3d T_yaw_pitch = Eigen::Isometry3d::Identity();
      T_yaw_pitch.linear() = yaw_pitch.toRotationMatrix();
      T_yaw_pitch.translation() = Eigen::Vector3d(-0.1, 0, 0.1);
      Eigen::Isometry3d T_pitch_cam = Eigen::Isometry3d::Identity();
      T_pitch_cam.linear() = Eigen::Matrix3d::Identity();
      T_pitch_cam.translation() = Eigen::Vector3d(0.12, 0.0, 0.05);

      Eigen::Isometry3d T =
          T_base_main * T_main_yaw * T_yaw_pitch * T_pitch_cam;

      const double rotation_error =
          Eigen::AngleAxisd(T.linear().transpose() * T_t.linear()).angle();

      double translation_error = (T.translation() - T_t.translation()).norm();
      std::string result = "";

      if (rotation_error < 1e-3 && translation_error < 1e-3)
        result = "[PASS]";
      else
        result = "[FAIL]";
      RCLCPP_INFO(get_logger(),
                  "[FK Check] Angle errors: %f; Translation error: %f; %s",
                  rotation_error, translation_error, result.c_str());
    } catch (const tf2::TransformException &e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "transform error: %s", e.what());
      return;
    }
  });
}

} // namespace RM2027

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<RM2027::ArmorLocalizer>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}