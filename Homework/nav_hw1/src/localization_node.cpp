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

#include "nav_hw1_localization/map_utils.hpp"

class LocalizationNode : public rclcpp::Node {
public:
  LocalizationNode() : Node("localization_node") {
    const std::string default_map_file =
        ament_index_cpp::get_package_share_directory("nav_hw1_localization") + "/map/map.pgm";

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
    // nav_hw1_localization/map_utils.hpp 中的辅助函数会构建完全相同的三维地图：
    //
      hw6::MapData map = hw6::loadMapPGM(map_file_, resolution_, origin_x_, origin_y_);
      auto map_pcl = hw6::buildMapPointCloud(map, wall_height_, wall_sample_step_);
    //
    // 空闲栅格在 z = 0 处变为地面点；占据栅格（包括方形边界）
    // 变为 5 米高的墙柱。
    //
    // small_gicp 不能直接接受 pcl::PointCloud。
    // 需要把点复制到 std::vector<Eigen::Vector3d>，然后构造 small_gicp 点云：
    //
      std::vector<Eigen::Vector3d> points;
      points.reserve(map_pcl->size());
      for (const auto& p : map_pcl->points) points.emplace_back(p.x, p.y, p.z);
      target_cloud_ = std::make_shared<small_gicp::PointCloud>(points);
    
    // 在这里对目标点云只预处理一次，不要在每次回调中重复：
    //
      target_cloud_ = small_gicp::voxelgrid_sampling(*target_cloud_, target_voxel_size_);
      target_tree_ = std::make_shared<small_gicp::KdTree<small_gicp::PointCloud>>(target_cloud_);
      small_gicp::estimate_covariances(*target_cloud_, *target_tree_, num_neighbors_);
    
    // GICP 需要每个点的局部协方差。K-d 树既用于协方差估计，
    // 也用于 GICP 内部的最近邻搜索。
    // ============================================================================

    // TF 发布器（发 map -> odom）和监听器（查 odom -> base_link）已初始化好；
    // 未实现 TODO 前默认以 10 Hz 广播单位阵 map -> odom，方便先在 RViz2 中观察模拟里程计漂移。
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    tf_timer_ = create_wall_timer(std::chrono::milliseconds(10), [this]() {
    // const rclcpp::Time stamp = now() + rclcpp::Duration::from_seconds(0.1);

    //   const auto odom_tf = tf_buffer_->lookupTransform(
    //   odom_frame_, base_frame_, tf2::TimePointZero);

    //   Eigen::Isometry3d odom_to_base = Eigen::Isometry3d::Identity();
    //   odom_to_base.translation() = Eigen::Vector3d(
    //       odom_tf.transform.translation.x,
    //       odom_tf.transform.translation.y,
    //       odom_tf.transform.translation.z);
    //   const Eigen::Quaterniond q(
    //       odom_tf.transform.rotation.w,
    //       odom_tf.transform.rotation.x,
    //       odom_tf.transform.rotation.y,
    //       odom_tf.transform.rotation.z);
    //   odom_to_base.linear() = q.normalized().toRotationMatrix();
    //   publishTransform(stamp, odom_frame_, base_frame_, odom_to_base);
      
    publishTransform(now(), map_frame_, odom_frame_, last_map_to_odom_);
});

    pointcloud_subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        scan_topic_, rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) { pointCloudCallback(msg); });

    RCLCPP_INFO(get_logger(), "Loading map from %s", map_file_.c_str());
    RCLCPP_INFO(get_logger(), "Waiting for point clouds on %s", scan_topic_.c_str());
  }

private:
  // 工具函数：把 PCL 点云转为 small_gicp 点云（可直接在任务 1 / 任务 3 中调用）
  static std::shared_ptr<small_gicp::PointCloud> pclToSmallGicp(
      const pcl::PointCloud<pcl::PointXYZ>& pcl_cloud) {
    std::vector<Eigen::Vector3d> pts;
    pts.reserve(pcl_cloud.size());
    for (const auto& p : pcl_cloud.points) pts.emplace_back(p.x, p.y, p.z);
    return std::make_shared<small_gicp::PointCloud>(pts);
  }

  // 工具函数：把 Eigen::Isometry3d 发布为 TF TransformStamped（可在任务 3 中直接调用）
  void publishTransform(const rclcpp::Time& stamp, const std::string& parent_frame,
                        const std::string& child_frame, const Eigen::Isometry3d& T) {
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = stamp;
    tf_msg.header.frame_id = parent_frame;
    tf_msg.child_frame_id = child_frame;
    tf_msg.transform.translation.x = T.translation().x();
    tf_msg.transform.translation.y = T.translation().y();
    tf_msg.transform.translation.z = T.translation().z();
    const Eigen::Quaterniond q(T.linear());
    tf_msg.transform.rotation.x = q.x();
    tf_msg.transform.rotation.y = q.y();
    tf_msg.transform.rotation.z = q.z();
    tf_msg.transform.rotation.w = q.w();
    tf_broadcaster_->sendTransform(tf_msg);
  }

  void pointCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    // ============================================================================
    // TODO(学生) 任务 3：用静态地图做 GICP 定位并发布 TF。
    //
    // 1. 把 ROS 消息转换为 PCL 点云：
    if (target_cloud_ == nullptr || target_tree_ == nullptr) 
    {
      RCLCPP_WARN_ONCE(get_logger(), "Static target point is not initialized.");
      return;
    }
    pcl::PointCloud<pcl::PointXYZ> scan_pcl;
    pcl::fromROSMsg(*msg, scan_pcl);
    if (scan_pcl.empty()) { return; }
    
    // 2. 把扫描转换为 small_gicp 点云：
    std::vector<Eigen::Vector3d> scan_points;
    scan_points.reserve(scan_pcl.size());
    for (const auto& p : scan_pcl.points) 
    {
      scan_points.emplace_back(p.x, p.y, p.z);
    }
    auto source_cloud = std::make_shared<small_gicp::PointCloud>(scan_points);
    
    // 3. 预处理扫描，选择 GICP 的初始猜测，然后运行 GICP：
    source_cloud = small_gicp::voxelgrid_sampling(*source_cloud, source_voxel_size_);
    small_gicp::estimate_covariances(*source_cloud, num_neighbors_);
    
    //    GICP 是局部配准，初始猜测需要足够接近真实位姿。这里有两种选择：
    //
    //   (a) 最简单：用上一帧静态地图定位得到的 current_pose_（map -> base）。
    //       但静态地图扫描只有 1 Hz；机器人快速转向时，上一帧的朝向可能已经
    //       偏离很多。
    //
    //   (b) 推荐：用仿真的里程计做运动预测。仿真以 100 Hz 发布
    //       odom -> base_link，可以查询当前扫描时刻的里程计位姿：
    //         T_odom_base_now = lookupTransform(odom_frame_, base_frame_,
    //                                           msg->header.stamp, timeout)
    //       再用上一次已经算出的 map -> odom 修正把里程计位姿拉回 map：
    //         T_map_base_guess = last_map_to_odom_ * T_odom_base_now
    //       所以初始猜测是已保存的 map -> odom 修正与当前里程计位姿的乘积。
    //       注意 last_map_to_odom_ 是上一次 GICP 后得到的 map -> odom，不是
    //       map -> base；初始时它是单位变换，表示 map 和 odom 原点对齐。
    //       如果 TF 查询失败，或者还没有可用的 map -> odom，就回退到 (a)。
    //
    //    伪代码：
    //      Eigen::Isometry3d initial_guess = current_pose_;
    //      if (query_odom_to_base_success && have_map_to_odom_) {
    //        initial_guess = last_map_to_odom_ * odom_to_base;
    //      }
    //      auto result = registration_.align(
    //          *target_cloud_, *source_cloud, *target_tree_, initial_guess);
    //
    //    查询时使用扫描消息的时间戳，不要用当前时间；odom_tf_timeout_ 给出
    //    允许等待的时间。查询失败（例如 TF 尚未到达）时捕获
    //    tf2::TransformException 并回退。这个初始猜测只影响 GICP 是否容易收敛；
    //    最终的 map -> base_link 仍由 result.T_target_source 给出。
    //    先检查 result.converged（以及内点数量），再更新 current_pose_。
    //
    // 4. 计算并发布 map -> odom：
    //    第 3 步如果已经成功查询到 odom -> base_link，可以直接复用；否则再查询
    //    一次。然后计算
    //      T_map_odom = T_map_base * T_odom_base^{-1}
    //    并用 TransformBroadcaster 发布 map -> odom。
    //    TF 查询失败时沿用上一次 map -> odom。
    //    不要每帧重置 current_pose_。
    // ============================================================================
    Eigen::Isometry3d odom_to_base = Eigen::Isometry3d::Identity();
    bool have_odom_to_base_ = false;
    try{
      const auto odom_tf = tf_buffer_ ->lookupTransform
      (odom_frame_, base_frame_, msg ->header.stamp,
      rclcpp::Duration::from_seconds(odom_tf_timeout_));
      const Eigen::Quaterniond odom_quaterniond(
        odom_tf.transform.rotation.w,
        odom_tf.transform.rotation.x,
        odom_tf.transform.rotation.y,
        odom_tf.transform.rotation.z);

      odom_to_base.setIdentity();
      odom_to_base.translation() = Eigen::Vector3d(
        odom_tf.transform.translation.x,
        odom_tf.transform.translation.y,
        odom_tf.transform.translation.z);
      odom_to_base.linear() = odom_quaterniond.normalized().toRotationMatrix();
      have_odom_to_base_ = true;
    } catch (const tf2::TransformException& ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
      "Failed to lookup %s -> %s: %s", odom_frame_.c_str(), base_frame_.c_str(), ex.what());
    }

    Eigen::Isometry3d initial_guess = current_pose_;
    if (have_odom_to_base_ && have_map_to_odom_)
    {
      initial_guess = last_map_to_odom_ * odom_to_base;
    }
    const auto result = registration_.align(
      *target_cloud_, *source_cloud, *target_tree_, initial_guess);

    if (result.converged && result.num_inliers >= 10)
    {
      current_pose_ = result.T_target_source;
      RCLCPP_INFO(get_logger(),
        "GICP converged: inliers = %zu, pose = (%.3f, %.3f, %.3f)",
        result.num_inliers, current_pose_.translation().x(),
        current_pose_.translation().y(), 
        std::atan2(current_pose_.linear()(1, 0),
                   current_pose_.linear()(0, 0)));

    if (have_odom_to_base_) 
    {
      last_map_to_odom_ = current_pose_ * odom_to_base.inverse();
      have_map_to_odom_ = true;
    }
    } else {
      RCLCPP_WARN(get_logger(), "GICP rejected: converged = %s, inliers  = %zu",
                  result.converged ? "true" : "false", result.num_inliers);
    }

    // if (have_odom_to_base_)
    // {
    //   const rclcpp::Time stamp =
    //       rclcpp::Time(msg->header.stamp) + rclcpp::Duration::from_seconds(0.10);
    //   publishTransform(stamp, odom_frame_, base_frame_, odom_to_base);
    // }

    if (have_map_to_odom_)
    {
      publishTransform(msg->header.stamp, map_frame_, odom_frame_, last_map_to_odom_);
    }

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
  rclcpp::TimerBase::SharedPtr tf_timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LocalizationNode>());
  rclcpp::shutdown();
  return 0;
}
