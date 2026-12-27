#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>                       // 3D 刚体变换 Isometry3d 与四元数 Quaterniond
#include <pcl/io/pcd_io.h>                      // 读写 .pcd 点云文件
#include <pcl/point_types.h>                    // pcl::PointXYZ 点类型
#include <pcl_conversions/pcl_conversions.h>    // pcl::toROSMsg：PCL 点云 <-> ROS 2 PointCloud2 互转

#include <geometry_msgs/msg/transform_stamped.hpp> // 带时间戳的坐标变换消息（用于发布 TF）
#include <rclcpp/rclcpp.hpp>                       // ROS 2 C++ 核心库（Node、Publisher、Timer、参数等）
#include <sensor_msgs/msg/point_cloud2.hpp>        // ROS 2 标准点云消息类型
#include <tf2_ros/transform_broadcaster.h>         // 动态 TF 广播器（持续发布坐标系父子关系）

#include <small_gicp/ann/kdtree.hpp>               // K-d 树：加速最近邻搜索
#include <small_gicp/factors/gicp_factor.hpp>      // GICP 分布到分布误差项
#include <small_gicp/points/point_cloud.hpp>       // small_gicp 点云容器（坐标 + 局部协方差）
#include <small_gicp/registration/reduction.hpp>   // 归约方式（单线程 SerialReduction）
#include <small_gicp/registration/registration.hpp> // 底层配准器模板 Registration
#include <small_gicp/util/downsampling.hpp>        // 体素降采样 voxelgrid_sampling
#include <small_gicp/util/normal_estimation.hpp>   // 局部协方差估计 estimate_covariances

using namespace std::chrono_literals; // 支持 200ms 这样的时间字面量写法

// 最小 ROS 2 定位演示节点：
// 演示 PointCloud2 发布（含 SensorDataQoS）+ small_gicp 配准 + REP-105 TF 广播 + 运行时参数切换
class GicpTfDemoNode : public rclcpp::Node {
public:
  GicpTfDemoNode() : Node("gicp_tf_demo_node") {
    // 1. 声明 ROS 2 参数（启动时可通过 --ros-args -p 覆盖，运行中也可 ros2 param set 动态修改）
    this->declare_parameter<std::string>("source_pcd", "../data/source.pcd");
    this->declare_parameter<std::string>("target_pcd", "../data/target.pcd");
    // true: 发布 GICP 算出的 map -> odom 纠偏量；false: 发固定零变换（模拟纯里程计未纠偏）
    this->declare_parameter<bool>("use_global_localization", true);

    // 2. 读取点云路径，并用 PCL 加载源点云（雷达扫描）与目标点云（先验地图）
    const auto source_path = this->get_parameter("source_pcd").as_string();
    const auto target_path = this->get_parameter("target_pcd").as_string();

    pcl::PointCloud<pcl::PointXYZ> source_pcl, target_pcl;
    if (pcl::io::loadPCDFile(source_path, source_pcl) < 0 ||
        pcl::io::loadPCDFile(target_path, target_pcl) < 0) {
      RCLCPP_ERROR(get_logger(), "Failed to load PCD files: %s, %s",
                   source_path.c_str(), target_path.c_str());
      throw std::runtime_error("PCD load failed");
    }

    // 3. 运行一次 small_gicp 配准，算出把雷达点云对齐到地图的变换 T_map_odom
    //    （本演示中 odom -> base_link 设为单位阵，因此 T_map_odom 等价于 T_map_base）
    T_map_odom_ = run_gicp(source_pcl, target_pcl);
    RCLCPP_INFO(get_logger(),
                "GICP done! Translation: (%.3f, %.3f, %.3f)",
                T_map_odom_.translation().x(),
                T_map_odom_.translation().y(),
                T_map_odom_.translation().z());

    // 4. 预先将 PCL 点云转为 ROS 2 的 PointCloud2 消息，并绑定各自所在的坐标系（frame_id）
    //    - 先验地图固定在 map 坐标系下
    //    - 雷达扫描绑定在机器人本体 base_link 坐标系下（RViz 会按 TF 树自动把它变换到 map 中显示）
    pcl::toROSMsg(target_pcl, map_msg_);
    map_msg_.header.frame_id = "map";

    pcl::toROSMsg(source_pcl, scan_msg_);
    scan_msg_.header.frame_id = "base_link";

    // 5. 创建点云发布者，顺便演示两种常见 QoS（通信策略）：
    //    - /map_cloud  使用默认队列长度 10（Reliable，类似 TCP，确保地图不丢）
    //    - /scan_cloud 使用 SensorDataQoS（Best-Effort，类似 UDP，高频传感器宁可丢帧也不卡顿）
    map_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/map_cloud", 10);
    scan_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/scan_cloud", rclcpp::SensorDataQoS());

    // 6. 创建动态 TF 广播器，并启动 200ms（5 Hz）定时器周期性发布 TF 与点云
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    timer_ = this->create_wall_timer(200ms, std::bind(&GicpTfDemoNode::on_timer, this));
  }

private:
  // 与 1_pointcloud_registration/2_gicp_pipeline.cpp 相同的底层 GICP 流程：
  // 体素降采样 -> 建 K-d 树 -> 估计局部协方差 -> GICP 配准
  Eigen::Isometry3d run_gicp(const pcl::PointCloud<pcl::PointXYZ> &src_pcl,
                             const pcl::PointCloud<pcl::PointXYZ> &tgt_pcl) {
    std::vector<Eigen::Vector3d> src_pts, tgt_pts;
    src_pts.reserve(src_pcl.size());
    tgt_pts.reserve(tgt_pcl.size());
    for (const auto &p : src_pcl) src_pts.emplace_back(p.x, p.y, p.z);
    for (const auto &p : tgt_pcl) tgt_pts.emplace_back(p.x, p.y, p.z);

    // 0.1 m 体素降采样，减少点数以保证实时性
    auto src = small_gicp::voxelgrid_sampling(*std::make_shared<small_gicp::PointCloud>(src_pts), 0.1);
    auto tgt = small_gicp::voxelgrid_sampling(*std::make_shared<small_gicp::PointCloud>(tgt_pts), 0.1);

    // 建 K-d 树并用 20 个最近邻估计局部协方差（实战节点中静态地图只需启动时算一次）
    auto src_tree = std::make_shared<small_gicp::KdTree<small_gicp::PointCloud>>(src);
    auto tgt_tree = std::make_shared<small_gicp::KdTree<small_gicp::PointCloud>>(tgt);
    small_gicp::estimate_covariances(*src, *src_tree, 20);
    small_gicp::estimate_covariances(*tgt, *tgt_tree, 20);

    // 执行 GICP 配准，返回将 source 变换到 target 的 3D 刚体变换
    small_gicp::Registration<small_gicp::GICPFactor, small_gicp::SerialReduction> reg;
    auto res = reg.align(*tgt, *src, *tgt_tree, Eigen::Isometry3d::Identity());
    return res.T_target_source;
  }

  // 定时器回调（5 Hz）：每次触发时同步更新时间戳、广播 TF 并发布点云
  void on_timer() {
    // 统一使用当前节点时钟，保证同一周期内的 TF 和点云时间戳严格对齐
    const auto now = this->get_clock()->now();
    // 实时读取参数值，从而支持在终端用 ros2 param set 动态开关全局定位
    const bool use_global = this->get_parameter("use_global_localization").as_bool();

    // 1. 广播 REP-105 标准 TF 链：map -> odom -> base_link
    // (a) map -> odom：开启全局定位时发布 GICP 纠偏量；关闭时发单位阵（模拟纯里程计未纠偏）
    const Eigen::Isometry3d T_mo = use_global ? T_map_odom_ : Eigen::Isometry3d::Identity();
    // ROS 2 的 TF 旋转统一用四元数 (x, y, z, w) 表示，这里把 3x3 旋转矩阵转为四元数
    const Eigen::Quaterniond q_mo(T_mo.linear());

    geometry_msgs::msg::TransformStamped tf_map_odom;
    tf_map_odom.header.stamp = now;
    tf_map_odom.header.frame_id = "map";        // 父坐标系
    tf_map_odom.child_frame_id = "odom";        // 子坐标系
    tf_map_odom.transform.translation.x = T_mo.translation().x();
    tf_map_odom.transform.translation.y = T_mo.translation().y();
    tf_map_odom.transform.translation.z = T_mo.translation().z();
    tf_map_odom.transform.rotation.x = q_mo.x();
    tf_map_odom.transform.rotation.y = q_mo.y();
    tf_map_odom.transform.rotation.z = q_mo.z();
    tf_map_odom.transform.rotation.w = q_mo.w();

    // (b) odom -> base_link：本演示为静态单帧，直接设为单位变换（w = 1, x = y = z = 0 表示无旋转）
    geometry_msgs::msg::TransformStamped tf_odom_base;
    tf_odom_base.header.stamp = now;
    tf_odom_base.header.frame_id = "odom";
    tf_odom_base.child_frame_id = "base_link";
    tf_odom_base.transform.rotation.w = 1.0;

    // 一次批量发送两条 TF 边，保持时间戳完全一致
    tf_broadcaster_->sendTransform({tf_map_odom, tf_odom_base});

    // 2. 更新时间戳并发布点云，供 RViz2 直观对比对齐前后效果
    map_msg_.header.stamp = now;
    scan_msg_.header.stamp = now;
    map_pub_->publish(map_msg_);
    scan_pub_->publish(scan_msg_);
  }

  Eigen::Isometry3d T_map_odom_ = Eigen::Isometry3d::Identity(); // 缓存 GICP 算出的纠偏变换
  sensor_msgs::msg::PointCloud2 map_msg_;                        // 缓存先验地图点云消息
  sensor_msgs::msg::PointCloud2 scan_msg_;                       // 缓存雷达扫描点云消息
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr scan_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
};

// argc / argv 透传给 rclcpp::init，用于解析 --ros-args -p 等 ROS 2 命令行参数
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);                         // 初始化 ROS 2 客户端库
  rclcpp::spin(std::make_shared<GicpTfDemoNode>()); // 阻塞运行节点事件循环，直到 Ctrl+C
  rclcpp::shutdown();                               // 清理并关闭 ROS 2
  return 0;
}
