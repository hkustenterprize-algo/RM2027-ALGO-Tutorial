#include "sentry_tf_pkg/armor_localizer.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include <Eigen/src/Core/GlobalFunctions.h>
#include <Eigen/src/Core/Matrix.h>
#include <Eigen/src/Geometry/AngleAxis.h>
#include <Eigen/src/Geometry/Transform.h>
#include <cmath>
#include <memory>
#include <rclcpp/logging.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace RM2027 {
ArmorLocalizer::ArmorLocalizer()
    : rclcpp::Node("armor_localizer"), start_(now()) {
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
                  "world", "camera_link", tf2::TimePointZero);
              Eigen::Isometry3d t = tf2::transformToEigen(tf);
              Eigen::Vector3d p_world =
                  t * Eigen::Vector3d(p_cam.x, p_cam.y, p_cam.z);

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
                                   "transform error");
            }
            return;
          });
  joint_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10, [this](const sensor_msgs::msg::JointState &msg) {
        cache.push({msg, now()});
      });

  timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {
    if (cache.empty())
      return;

    auto pack = cache.front();
    cache.pop();
    Eigen::Isometry3d T_t;

    while (1) {
      try {
        const auto tf = tf_buffer_->lookupTransform("base_link", "camera_link",
                                                    pack.second);
        T_t = tf2::transformToEigen(tf);
        break;
      } catch (tf2::BackwardExtrapolationException &e) {
        if (cache.empty())
          return;

        auto pack = cache.front();
        cache.pop();
      }
    }
    auto position = pack.first.position;
    Eigen::AngleAxisd base_main(position[0], Eigen::Vector3d(0, 0, 1));
    Eigen::Isometry3d T_base_main;
    T_base_main.linear() = base_main.toRotationMatrix();
    T_base_main.translation() = Eigen::Vector3d(0, 0, 0);
    Eigen::AngleAxisd main_yaw(position[1], Eigen::Vector3d(0, 0, 1));
    Eigen::Isometry3d T_main_yaw;
    T_main_yaw.linear() = main_yaw.toRotationMatrix();
    T_main_yaw.translation() = Eigen::Vector3d(0.5, 0, 0);
    Eigen::AngleAxisd yaw_pitch(position[2], Eigen::Vector3d(0, 1, 0));
    Eigen::Isometry3d T_yaw_pitch;
    T_yaw_pitch.linear() = yaw_pitch.toRotationMatrix();
    T_yaw_pitch.translation() = Eigen::Vector3d(-0.1, 0, 0.1);
    Eigen::Isometry3d T_pitch_cam;
    T_pitch_cam.linear() = Eigen::Matrix3d::Identity();
    T_pitch_cam.translation() = Eigen::Vector3d(0.12, 0.0, 0.05);

    Eigen::Isometry3d T = T_base_main * T_main_yaw * T_yaw_pitch * T_pitch_cam;

    Eigen::Vector3d ea1 = T.linear().eulerAngles(2, 1, 0);
    Eigen::Vector3d ea2 = T_t.linear().eulerAngles(2, 1, 0);

    Eigen::Vector3d angle_error = (ea1 - ea2).unaryExpr([](double angle) {
      return std::atan2(std::sin(angle), std::cos(angle));
    });
    double err_yaw = std::abs(angle_error.z());
    double err_pitch = std::abs(angle_error.y());
    double err_roll = std::abs(angle_error.x());

    double translation_error = (T.translation() - T_t.translation()).norm();
    std::string result = "";

    if (err_yaw < 1e-3 && err_pitch < 1e-3 && err_roll < 1e-3 &&
        translation_error < 1e-3)
      result = "[PASS]";
    else
      result = "[FAIL]";
    RCLCPP_INFO(
        get_logger(),
        "[FK Check] Angle errors: %f, %f, %f; Translation error: %f; %s",
        err_yaw, err_pitch, err_roll, translation_error, result.c_str());
  });
}

} // namespace RM2027

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<RM2027::ArmorLocalizer>();
  rclcpp::spin(node);
  return 0;
}