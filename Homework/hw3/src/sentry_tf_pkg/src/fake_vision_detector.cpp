#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace RM2027 {

// 虚拟视觉检测节点（模拟 Lecture 4 的单目识别 + PnP 解算输出）
// 给定敌方步兵装甲板在 world 系下的真实位置，结合当前 TF
// 实时计算它在相机坐标系下的 3D 坐标， 发布到 /armor/in_camera，并在 RViz2
// 中以半透明绿球显示真值位置供对比验收。
class FakeVisionDetector : public rclcpp::Node {
public:
  FakeVisionDetector()
      : Node("fake_vision_detector"), start_time_(this->now()) {
    target_world_xyz_ = this->declare_parameter<std::vector<double>>(
        "target_world_xyz", {3.0, 1.0, 0.5});
    moving_target_ = this->declare_parameter<bool>("moving_target", false);
    camera_frame_ =
        this->declare_parameter<std::string>("camera_frame", "camera_link");
    const double publish_rate_hz =
        this->declare_parameter<double>("publish_rate_hz", 10.0);

    if (target_world_xyz_.size() != 3) {
      RCLCPP_WARN(this->get_logger(),
                  "Parameter target_world_xyz must have 3 elements, falling "
                  "back to [3.0, 1.0, 0.5]");
      target_world_xyz_ = {3.0, 1.0, 0.5};
    }

    armor_pub_ = this->create_publisher<geometry_msgs::msg::PointStamped>(
        "/armor/in_camera", 10);
    gt_marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>(
        "/armor/gt_marker", 10);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ =
        std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, false);

    const auto period =
        std::chrono::duration<double>(1.0 / std::max(publish_rate_hz, 1.0));
    timer_ = this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::milliseconds>(period),
        [this]() { publishObservation(); });

    RCLCPP_INFO(this->get_logger(),
                "FakeVisionDetector started: camera_frame='%s', "
                "moving_target=%s, target_world=(%.2f, %.2f, %.2f)",
                camera_frame_.c_str(), moving_target_ ? "true" : "false",
                target_world_xyz_[0], target_world_xyz_[1],
                target_world_xyz_[2]);
  }

private:
  Eigen::Vector3d computeGroundTruthWorld(double elapsed_sec) const {
    if (!moving_target_) {
      return Eigen::Vector3d(target_world_xyz_[0], target_world_xyz_[1],
                             target_world_xyz_[2]);
    }
    // 敌方步兵绕场巡逻轨迹（Bonus 使用）
    const double x = 2.5 * std::cos(0.4 * elapsed_sec);
    const double y = 2.5 * std::sin(0.4 * elapsed_sec);
    const double z = 0.6 + 0.25 * std::sin(0.8 * elapsed_sec);
    return Eigen::Vector3d(x, y, z);
  }

  void publishObservation() {
    const auto now = this->now();
    const double elapsed = (now - start_time_).seconds();
    const Eigen::Vector3d p_world_gt = computeGroundTruthWorld(elapsed);

    // 发布半透明绿球真值 Marker（供 RViz2 直观对照）
    visualization_msgs::msg::Marker gt_marker;
    gt_marker.header.stamp = now;
    gt_marker.header.frame_id = "world";
    gt_marker.ns = "armor_gt";
    gt_marker.id = 0;
    gt_marker.type = visualization_msgs::msg::Marker::SPHERE;
    gt_marker.action = visualization_msgs::msg::Marker::ADD;
    gt_marker.pose.position.x = p_world_gt.x();
    gt_marker.pose.position.y = p_world_gt.y();
    gt_marker.pose.position.z = p_world_gt.z();
    gt_marker.pose.orientation.w = 1.0;
    gt_marker.scale.x = 0.24;
    gt_marker.scale.y = 0.24;
    gt_marker.scale.z = 0.24;
    gt_marker.color.r = 0.1f;
    gt_marker.color.g = 0.9f;
    gt_marker.color.b = 0.2f;
    gt_marker.color.a = 0.45f;
    gt_marker_pub_->publish(gt_marker);

    try {
      // 查询 world 在 camera_frame 中的位姿 T_{cam, world}
      const auto tf = tf_buffer_->lookupTransform(camera_frame_, "world",
                                                  tf2::TimePointZero);
      const Eigen::Isometry3d T_cam_world = tf2::transformToEigen(tf);
      const Eigen::Vector3d p_cam = T_cam_world * p_world_gt;

      geometry_msgs::msg::PointStamped msg;
      msg.header.stamp = now;
      msg.header.frame_id = camera_frame_;
      msg.point.x = p_cam.x();
      msg.point.y = p_cam.y();
      msg.point.z = p_cam.z();
      armor_pub_->publish(msg);
    } catch (const tf2::TransformException &ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                           "Waiting for transform world -> %s: %s",
                           camera_frame_.c_str(), ex.what());
    }
  }

  rclcpp::Time start_time_;
  std::vector<double> target_world_xyz_;
  bool moving_target_{false};
  std::string camera_frame_;

  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr armor_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr gt_marker_pub_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace RM2027

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RM2027::FakeVisionDetector>());
  rclcpp::shutdown();
  return 0;
}
