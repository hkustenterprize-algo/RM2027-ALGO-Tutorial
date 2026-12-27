#include "sentry_tf_pkg/armor_localizer.hpp"

#include <chrono>
#include <cstddef>
#include <memory>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

namespace RM2027
{

ArmorLocalizer::ArmorLocalizer() : Node("armor_localizer")
{
  buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  listener_ = std::make_unique<tf2_ros::TransformListener>(*buffer_, this, false);

  world_publisher_ = create_publisher<geometry_msgs::msg::PointStamped>("/armor/in_world", 10);
  marker_publisher_ = create_publisher<visualization_msgs::msg::Marker>("/armor/marker", 10);

  armor_subscription_ = create_subscription<geometry_msgs::msg::PointStamped>
    ("/armor/in_camera", 10, 
    std::bind(&ArmorLocalizer::lookupTransform, this, std::placeholders::_1));
  joint_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", 10,
    std::bind(&ArmorLocalizer::cacheJointState, this, std::placeholders::_1));

  fk_timer_ = create_wall_timer(std::chrono::seconds(1), [this]() { checkFK(); });
}

void ArmorLocalizer::lookupTransform(const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  try 
  {
    const auto transform =
      buffer_->lookupTransform("world", msg->header.frame_id, tf2::TimePointZero);
    const Eigen::Isometry3d T_world_camera = tf2::transformToEigen(transform);
  
    const Eigen::Vector3d p_cam(msg->point.x, msg->point.y, msg->point.z);
    const Eigen::Vector3d p_world = T_world_camera * p_cam;

    geometry_msgs::msg::PointStamped world_msg;
    world_msg.header = msg->header;
    world_msg.header.frame_id = "world";
    world_msg.point.x = p_world.x();
    world_msg.point.y = p_world.y();
    world_msg.point.z = p_world.z();
    world_publisher_->publish(world_msg);

    visualization_msgs::msg::Marker marker;
    marker.header = world_msg.header;
    marker.ns = "armor";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::SPHERE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position = world_msg.point;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.18;
    marker.scale.y = 0.18;
    marker.scale.z = 0.18;
    marker.color.r = 1.0f;
    marker.color.g = 0.0f;
    marker.color.b = 0.0f;
    marker.color.a = 1.0f;
    marker_publisher_->publish(marker);

    RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), 1000,
    "p_cam=(%.3f, %.3f, %.3f) -> p_world=(%.3f, %.3f, %.3f)",
    p_cam.x(), p_cam.y(), p_cam.z(),
    p_world.x(), p_world.y(), p_world.z());
  } 
  catch (const tf2::TransformException & ex)
  {
    RCLCPP_WARN_THROTTLE(
    get_logger(), *get_clock(), 3000,
    "等待 TF world -> %s: %s", msg->header.frame_id.c_str(), ex.what());
  }
} 

void ArmorLocalizer::cacheJointState(const sensor_msgs ::msg::JointState::SharedPtr msg)
{
  for (std::size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
    if (msg->name[i] == "main_gimbal_joint") {
      q_main_ = msg->position[i];
    } else if (msg->name[i] == "small_yaw_joint") {
      q_yaw_ = msg->position[i];
    } else if (msg->name[i] == "small_pitch_joint") {
      q_pitch_ = msg->position[i];
    }
  }

  JointSample sample;
  sample.stamp = rclcpp::Time(msg->header.stamp);
  sample.q_main = q_main_;
  sample.q_yaw = q_yaw_;
  sample.q_pitch = q_pitch_;
  joint_history_.push_back(sample);

  while (joint_history_.size() > 100) {
    joint_history_.pop_front();
  }
}

void ArmorLocalizer::checkFK()
{
  if (joint_history_.empty()) {
    return;
  }

  auto compareFK = [this](const JointSample & sample,
                          const geometry_msgs::msg::TransformStamped & transform) {
    Eigen::Isometry3d T_base_main = Eigen::Isometry3d::Identity();
    T_base_main.linear() =
      Eigen::AngleAxisd(sample.q_main, Eigen::Vector3d::UnitZ()).toRotationMatrix();

    Eigen::Isometry3d T_main_yaw = Eigen::Isometry3d::Identity();
    T_main_yaw.translation() = Eigen::Vector3d(0.5, 0.0, 0.0);
    T_main_yaw.linear() =
      Eigen::AngleAxisd(sample.q_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();

    Eigen::Isometry3d T_yaw_pitch = Eigen::Isometry3d::Identity();
    T_yaw_pitch.translation() = Eigen::Vector3d(-0.1, 0.0, 0.1);
    T_yaw_pitch.linear() =
      Eigen::AngleAxisd(sample.q_pitch, Eigen::Vector3d::UnitY()).toRotationMatrix();

    Eigen::Isometry3d T_pitch_camera = Eigen::Isometry3d::Identity();
    T_pitch_camera.translation() = Eigen::Vector3d(0.12, 0.0, 0.05);

    const Eigen::Isometry3d T_base_camera =
      T_base_main * T_main_yaw * T_yaw_pitch * T_pitch_camera;
    const Eigen::Isometry3d T_from_tf = tf2::transformToEigen(transform);

    const double position_error =
      (T_base_camera.translation() - T_from_tf.translation()).norm();
    const Eigen::Quaterniond q_manual(T_base_camera.rotation());
    const Eigen::Quaterniond q_tf(T_from_tf.rotation());
    const double rotation_error = q_manual.angularDistance(q_tf);
    const bool pass = position_error < 1e-3 && rotation_error < 1e-3;

    RCLCPP_INFO(
      get_logger(), "[FK Check] pos_err=%.6e m, rot_err=%.6e rad -> %s",
      position_error, rotation_error, pass ? "PASS" : "FAIL");
  };

  try {
    const auto latest_transform =
      buffer_->lookupTransform("base_link", "camera_link", tf2::TimePointZero);
    const rclcpp::Time latest_stamp(latest_transform.header.stamp);

    for (const auto & sample : joint_history_) {
      if (sample.stamp == latest_stamp) {
        compareFK(sample, latest_transform);
        return;
      }
    }

    for (auto it = joint_history_.rbegin(); it != joint_history_.rend(); ++it) {
      try {
        const auto transform =
          buffer_->lookupTransform("base_link", "camera_link", it->stamp);
        compareFK(*it, transform);
        return;
      } catch (const tf2::TransformException &) {
        continue;
      }
    }

    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 3000,
      "[FK Check] 等待 TF base_link -> camera_link");
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 3000,
      "[FK Check] 等待 TF base_link -> camera_link: %s", ex.what());
  }
}
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RM2027::ArmorLocalizer>());
  rclcpp::shutdown();
  return 0;
}

