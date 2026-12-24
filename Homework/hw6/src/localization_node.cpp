#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/factors/gicp_factor.hpp>
#include <small_gicp/points/point_cloud.hpp>
#include <small_gicp/registration/reduction.hpp>
#include <small_gicp/registration/registration.hpp>
#include <small_gicp/util/downsampling.hpp>
#include <small_gicp/util/normal_estimation.hpp>

#include "hw6_localization/map_utils.hpp"

class LocalizationNode : public rclcpp::Node {
public:
  LocalizationNode() : Node("localization_node") {
    const std::string default_map_file =
        ament_index_cpp::get_package_share_directory("hw6_localization") + "/map/map.pgm";

    map_file_ = this->declare_parameter<std::string>("map_file", default_map_file);
    resolution_ = this->declare_parameter<double>("resolution", 0.05);
    origin_x_ = this->declare_parameter<double>("origin_x", -7.5);
    origin_y_ = this->declare_parameter<double>("origin_y", -0.5);
    wall_height_ = this->declare_parameter<double>("wall_height", 5.0);
    wall_sample_step_ = this->declare_parameter<double>("wall_sample_step", 0.2);
    sensor_height_ = this->declare_parameter<double>("sensor_height", 0.3);
    scan_topic_ = this->declare_parameter<std::string>("scan_topic", "simulation/scan_accumulated");
    map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_link");
    publish_map_to_odom_ = this->declare_parameter<bool>("publish_map_to_odom", false);
    odom_tf_timeout_ = this->declare_parameter<double>("odom_tf_timeout", 0.1);
    initial_pose_ = this->declare_parameter<std::vector<double>>("initial_pose", {0.0, 0.0, 0.0});
    target_voxel_size_ = this->declare_parameter<double>("target_voxel_size", 0.1);
    source_voxel_size_ = this->declare_parameter<double>("source_voxel_size", 0.1);
    num_neighbors_ = this->declare_parameter<int>("num_neighbors", 20);

    if (initial_pose_.size() < 3) {
      throw std::runtime_error("initial_pose must be [x, y, yaw]");
    }

    // 仿真节点和定位节点使用相同的初始位姿。
    // GICP 是局部方法，因此第一次扫描需要一个合理的初始猜测。
    current_pose_.setIdentity();
    current_pose_.translation() = Eigen::Vector3d(initial_pose_[0], initial_pose_[1], sensor_height_);
    current_pose_.linear() =
        Eigen::AngleAxisd(initial_pose_[2], Eigen::Vector3d::UnitZ()).toRotationMatrix();

    // ============================================================================
    // TODO(学生) 任务 1：加载并预处理静态地图点云。
    //
    // 地图图像与 simulation_node 使用的是同一个 map.pgm。
    // hw6_localization/map_utils.hpp 中的辅助函数会构建完全相同的三维地图：
    //
    //   hw6::MapData map = hw6::loadMapPGM(map_file_, resolution_, origin_x_, origin_y_);
    //   auto map_pcl = hw6::buildMapPointCloud(map, wall_height_, wall_sample_step_);
    //
    // 空闲栅格在 z = 0 处变为地面点；占据栅格（包括方形边界）
    // 变为 5 米高的墙柱。
    //
    // small_gicp 不能直接接受 pcl::PointCloud。
    // 需要把点复制到 std::vector<Eigen::Vector3d>，然后构造 small_gicp 点云：
    //
    //   std::vector<Eigen::Vector3d> points;
    //   points.reserve(map_pcl->size());
    //   for (const auto& p : map_pcl->points) points.emplace_back(p.x, p.y, p.z);
    //   target_cloud_ = std::make_shared<small_gicp::PointCloud>(points);
    //
    // 在这里对目标点云只预处理一次，不要在每次回调中重复：
    //
    //   target_cloud_ = small_gicp::voxelgrid_sampling(*target_cloud_, target_voxel_size_);
    //   target_tree_ = std::make_shared<small_gicp::KdTree<small_gicp::PointCloud>>(target_cloud_);
    //   small_gicp::estimate_covariances(*target_cloud_, *target_tree_, num_neighbors_);
    //
    // GICP 需要每个点的局部协方差。K-d 树既用于协方差估计，
    // 也用于 GICP 内部的最近邻搜索。
    // ============================================================================

    // ============================================================================
    // TODO(学生) 任务 2：初始化 TF 发布器和（组合模式下的）TF 监听器。
    //
    // 默认模式发布 map -> base_link。
    // 组合模式（publish_map_to_odom_ == true）发布 map -> odom，需要从 TF
    // 查询里程计的 odom -> base_link；所需 Buffer/Listener 成员已经声明。
    // 修正公式：T_map_odom = T_map_base * T_odom_base^{-1}
    // 同一个 TF 对只能由一个节点发布，并处理 TF 查询失败的情况。
    // ============================================================================

    pointcloud_subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        scan_topic_, rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { pointCloudCallback(msg); });

    RCLCPP_INFO(get_logger(), "Loading map from %s", map_file_.c_str());
    RCLCPP_INFO(get_logger(), "Waiting for point clouds on %s", scan_topic_.c_str());
  }

private:
  void pointCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    // ============================================================================
    // TODO(学生) 任务 3：用静态地图做 GICP 定位并发布 TF。
    //
    // 1. 把 ROS 消息转换为 PCL 点云：
    //      pcl::PointCloud<pcl::PointXYZ> scan_pcl;
    //      pcl::fromROSMsg(*msg, scan_pcl);
    //      if (scan_pcl.empty()) return;
    //
    // 2. 把扫描转换为 small_gicp 点云：
    //      std::vector<Eigen::Vector3d> scan_points;
    //      scan_points.reserve(scan_pcl.size());
    //      for (const auto& p : scan_pcl.points) scan_points.emplace_back(p.x, p.y, p.z);
    //      auto source_cloud = std::make_shared<small_gicp::PointCloud>(scan_points);
    //
    // 3. 预处理扫描，然后运行 GICP：
    //      source_cloud = small_gicp::voxelgrid_sampling(*source_cloud, source_voxel_size_);
    //      small_gicp::estimate_covariances(*source_cloud, num_neighbors_);
    //      Eigen::Isometry3d initial_guess = current_pose_;
    //      auto result = registration_.align(
    //          *target_cloud_, *source_cloud, *target_tree_, initial_guess);
    //
    //    初始猜测默认用上一帧 current_pose_；组合模式下建议用
    //    last_map_to_odom_ 和当前 odom -> base_link 预测。
    //    结果字段 T_target_source 就是 map -> base_link 变换。
    //    先检查 result.converged（以及内点数量），再更新 current_pose_。
    //
    // 4. 发布 TF：
    //    - 默认：map -> base_link；
    //    - 组合模式：先查 odom -> base_link，再发 map -> odom，
    //      T_map_odom = T_map_base * T_odom_base^{-1}。
    //    不要每帧重置 current_pose_；组合模式 TF 查询失败时沿用上一次修正。
    // ============================================================================

    (void)msg;
    RCLCPP_WARN_ONCE(get_logger(),
                     "GICP localization is not implemented yet. Follow the TODO comments "
                     "in localization_node.cpp.");
  }

  std::string map_file_;
  double resolution_ = 0.05;
  double origin_x_ = -7.5;
  double origin_y_ = -0.5;
  double wall_height_ = 5.0;
  double wall_sample_step_ = 0.2;
  double sensor_height_ = 0.3;
  std::string scan_topic_ = "simulation/scan_accumulated";
  std::string map_frame_ = "map";
  std::string odom_frame_ = "odom";
  std::string base_frame_ = "base_link";
  bool publish_map_to_odom_ = false;
  double odom_tf_timeout_ = 0.1;
  std::vector<double> initial_pose_{0.0, 0.0, 0.0};
  double target_voxel_size_ = 0.1;
  double source_voxel_size_ = 0.1;
  int num_neighbors_ = 20;

  Eigen::Isometry3d current_pose_ = Eigen::Isometry3d::Identity();
  std::shared_ptr<small_gicp::PointCloud> target_cloud_;
  std::shared_ptr<small_gicp::KdTree<small_gicp::PointCloud>> target_tree_;
  small_gicp::Registration<small_gicp::GICPFactor, small_gicp::SerialReduction> registration_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  Eigen::Isometry3d last_map_to_odom_ = Eigen::Isometry3d::Identity();
  bool have_map_to_odom_ = false;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_subscription_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LocalizationNode>());
  rclcpp::shutdown();
  return 0;
}
