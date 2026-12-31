#include "sentry_tf_pkg/armor_localizer.hpp"

#include <chrono>

#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

namespace RM2027
{

ArmorLocalizer::ArmorLocalizer()
: Node("armor_localizer")
{
  buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  listener_ = std::make_unique<tf2_ros::TransformListener>(*buffer_, this, false);

  world_pub_ = create_publisher<geometry_msgs::msg::PointStamped>("/armor/in_world", 10);
  marker_pub_ = create_publisher<visualization_msgs::msg::Marker>("/armor/marker", 10);

  armor_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
    "/armor/in_camera", 10,
    [this](const geometry_msgs::msg::PointStamped & msg) { onArmor(msg); });
  joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", 10,
    [this](const sensor_msgs::msg::JointState & msg) { onJoint(msg); });
  timer_ = create_wall_timer(std::chrono::seconds(1), [this]() { checkFk(); });
}

void ArmorLocalizer::onArmor(const geometry_msgs::msg::PointStamped & msg)
{
  Eigen::Isometry3d T_world_cam;
  try {
    T_world_cam = tf2::transformToEigen(
      buffer_->lookupTransform("world", msg.header.frame_id, tf2::TimePointZero));
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "no tf yet: %s", e.what());
    return;
  }

  Eigen::Vector3d p_cam(msg.point.x, msg.point.y, msg.point.z);
  Eigen::Vector3d p = T_world_cam * p_cam;

  geometry_msgs::msg::PointStamped out;
  out.header.stamp = msg.header.stamp;
  out.header.frame_id = "world";
  out.point = tf2::toMsg(p);
  world_pub_->publish(out);

  visualization_msgs::msg::Marker m;
  m.header = out.header;
  m.ns = "armor";
  m.type = visualization_msgs::msg::Marker::SPHERE;
  m.pose.position = out.point;
  m.pose.orientation.w = 1.0;
  m.scale.x = m.scale.y = m.scale.z = 0.18;
  m.color.r = 1.0;
  m.color.a = 1.0;
  marker_pub_->publish(m);

  RCLCPP_INFO_THROTTLE(
    get_logger(), *get_clock(), 1000, "p_cam (%.3f, %.3f, %.3f) -> p_world (%.3f, %.3f, %.3f)",
    p_cam.x(), p_cam.y(), p_cam.z(), p.x(), p.y(), p.z());
}

void ArmorLocalizer::onJoint(const sensor_msgs::msg::JointState & msg)
{
  last_joint_ = joint_;
  joint_ = msg;
}

void ArmorLocalizer::checkFk()
{
  // 用上一帧, 最新那帧的tf可能还没到
  if (last_joint_.position.size() < 3) return;
  double main_angle = last_joint_.position[0];
  double yaw_angle = last_joint_.position[1];
  double pitch_angle = last_joint_.position[2];

  // 数字都是urdf里的origin和axis
  Eigen::Isometry3d T_base_main = Eigen::Isometry3d::Identity();
  T_base_main.linear() = Eigen::AngleAxisd(main_angle, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  Eigen::Isometry3d T_main_yaw = Eigen::Isometry3d::Identity();
  T_main_yaw.linear() = Eigen::AngleAxisd(yaw_angle, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T_main_yaw.translation() = Eigen::Vector3d(0.5, 0, 0);

  Eigen::Isometry3d T_yaw_pitch = Eigen::Isometry3d::Identity();
  T_yaw_pitch.linear() = Eigen::AngleAxisd(pitch_angle, Eigen::Vector3d::UnitY()).toRotationMatrix();
  T_yaw_pitch.translation() = Eigen::Vector3d(-0.1, 0, 0.1);

  Eigen::Isometry3d T_pitch_cam = Eigen::Isometry3d::Identity();
  T_pitch_cam.translation() = Eigen::Vector3d(0.12, 0, 0.05);

  Eigen::Isometry3d T = T_base_main * T_main_yaw * T_yaw_pitch * T_pitch_cam;

  try {
    Eigen::Isometry3d T_tf = tf2::transformToEigen(
      buffer_->lookupTransform("base_link", "camera_link", last_joint_.header.stamp));
    double pos_err = (T.translation() - T_tf.translation()).norm();
    // 两个旋转还差多少角度
    Eigen::Matrix3d R_diff = T.linear().transpose() * T_tf.linear();
    double rot_err = Eigen::AngleAxisd(R_diff).angle();
    bool pass = pos_err < 1e-3 && rot_err < 1e-3;
    RCLCPP_INFO(
      get_logger(), "[FK Check] pos err %.2e m, rot err %.2e rad  %s",
      pos_err, rot_err, pass ? "PASS" : "FAIL");
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN(get_logger(), "[FK Check] %s", e.what());
  }
}

}  // namespace RM2027

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RM2027::ArmorLocalizer>());
  rclcpp::shutdown();
  return 0;
}
