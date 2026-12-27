#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>
#include <vector>

#include <Eigen/Core>
#include <pcl/common/transforms.h>               // 点云刚体变换
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

#include <small_gicp/ann/kdtree.hpp>             // K-d 树：加速最近邻搜索
#include <small_gicp/factors/gicp_factor.hpp>    // GICP 分布到分布误差项
#include <small_gicp/points/point_cloud.hpp>     // small_gicp 点云容器（同时存坐标与局部协方差）
#include <small_gicp/registration/reduction.hpp> // 归约方式（单线程 SerialReduction）
#include <small_gicp/registration/registration.hpp> // 底层配准器模板 Registration
#include <small_gicp/util/downsampling.hpp>      // 体素降采样 voxelgrid_sampling
#include <small_gicp/util/normal_estimation.hpp> // 局部协方差估计 estimate_covariances

// argc == 3 表示需要且仅需要：程序名(argv[0]) + source.pcd(argv[1]) + target.pcd(argv[2])
int main(int argc, char **argv) {
  if (argc != 3) {
    std::cerr << "Usage: " << argv[0] << " source.pcd target.pcd\n";
    return 1;
  }

  // 1. 加载源点云与目标点云，并构造 small_gicp 点云对象
  pcl::PointCloud<pcl::PointXYZ> source_pcl, target_pcl;
  if (pcl::io::loadPCDFile(argv[1], source_pcl) < 0 ||
      pcl::io::loadPCDFile(argv[2], target_pcl) < 0) {
    return 1;
  }

  std::vector<Eigen::Vector3d> source_points, target_points;
  for (const auto &p : source_pcl) source_points.emplace_back(p.x, p.y, p.z);
  for (const auto &p : target_pcl) target_points.emplace_back(p.x, p.y, p.z);

  auto source = std::make_shared<small_gicp::PointCloud>(source_points);
  auto target = std::make_shared<small_gicp::PointCloud>(target_points);

  // 2. 体素降采样（0.1 m 小方块）：大幅减少点数，保证实时配准速度
  source = small_gicp::voxelgrid_sampling(*source, 0.1);
  target = small_gicp::voxelgrid_sampling(*target, 0.1);
  std::cout << "Downsampled (leaf = 0.1 m): source " << source_points.size() << " -> " << source->size()
            << ", target " << target_points.size() << " -> " << target->size() << " points\n";

  // 3. 分别建立 K-d 树（在实战节点中，静态地图 target 的 K-d 树只需启动时建一次，后续每帧复用）
  auto target_tree = std::make_shared<small_gicp::KdTree<small_gicp::PointCloud>>(target);
  auto source_tree = std::make_shared<small_gicp::KdTree<small_gicp::PointCloud>>(source);

  // 4. 用每个点周围最近的 20 个邻居估计局部协方差（相当于给每个点“套贴合表面的小椭球”）
  small_gicp::estimate_covariances(*target, *target_tree, 20);
  small_gicp::estimate_covariances(*source, *source_tree, 20);

  // 5. 运行 GICP 配准：借助 target_tree 加速最近邻查询，从单位阵初值优化出 T_target_source
  small_gicp::Registration<small_gicp::GICPFactor, small_gicp::SerialReduction> registration;
  auto result = registration.align(*target, *source, *target_tree, Eigen::Isometry3d::Identity());

  // 6. 打印收敛状态、残差、有效内点数，以及直观的平移和欧拉角
  const Eigen::Vector3d t = result.T_target_source.translation();
  const Eigen::Matrix3d R = result.T_target_source.linear();
  const double yaw   = std::atan2(R(1, 0), R(0, 0)) * 180.0 / M_PI;
  const double pitch = std::asin(std::clamp(-R(2, 0), -1.0, 1.0)) * 180.0 / M_PI;
  const double roll  = std::atan2(R(2, 1), R(2, 2)) * 180.0 / M_PI;

  std::cout << "Converged: " << std::boolalpha << result.converged << "\n"
            << "Error: " << result.error << ", Inliers: " << result.num_inliers << "\n"
            << "Translation (x, y, z) [m]: " << t.transpose() << "\n"
            << "Euler (yaw, pitch, roll) [deg]: " << yaw << ", " << pitch << ", " << roll << "\n";

  // 7. 保存对齐后的点云供 view_pcd.py 可视化对比
  pcl::PointCloud<pcl::PointXYZ> aligned_pcl;
  pcl::transformPointCloud(source_pcl, aligned_pcl, result.T_target_source.matrix().cast<float>());
  pcl::io::savePCDFileASCII("/tmp/aligned.pcd", aligned_pcl);
}
