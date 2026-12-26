#include <iostream>
#include <memory>
#include <vector>

#include <Eigen/Core>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/factors/gicp_factor.hpp>
#include <small_gicp/points/point_cloud.hpp>
#include <small_gicp/registration/reduction.hpp>
#include <small_gicp/registration/registration.hpp>
#include <small_gicp/util/downsampling.hpp>
#include <small_gicp/util/normal_estimation.hpp>

int main(int argc, char **argv) {
  if (argc != 3)
    return 1;

  pcl::PointCloud<pcl::PointXYZ> source_pcl, target_pcl;
  pcl::io::loadPCDFile(argv[1], source_pcl);
  pcl::io::loadPCDFile(argv[2], target_pcl);

  std::vector<Eigen::Vector3d> source_points, target_points;
  for (const auto &p : source_pcl) source_points.emplace_back(p.x, p.y, p.z);
  for (const auto &p : target_pcl) target_points.emplace_back(p.x, p.y, p.z);

  auto source = std::make_shared<small_gicp::PointCloud>(source_points);
  auto target = std::make_shared<small_gicp::PointCloud>(target_points);

  // 体素降采样
  source = small_gicp::voxelgrid_sampling(*source, 0.1);
  target = small_gicp::voxelgrid_sampling(*target, 0.1);

  // 为 target 和 source 建立 K-d 树
  auto target_tree = std::make_shared<small_gicp::KdTree<small_gicp::PointCloud>>(target);
  auto source_tree = std::make_shared<small_gicp::KdTree<small_gicp::PointCloud>>(source);

  // GICP 需要每个点的局部协方差
  small_gicp::estimate_covariances(*target, *target_tree, 20);
  small_gicp::estimate_covariances(*source, *source_tree, 20);

  // GICP 配准，target 的最近邻搜索使用 K-d 树
  small_gicp::Registration<small_gicp::GICPFactor, small_gicp::SerialReduction> registration;
  auto result = registration.align(*target, *source, *target_tree, Eigen::Isometry3d::Identity());

  std::cout << "converged: " << result.converged << "\n"
            << "error: " << result.error << "\n"
            << "num_inliers: " << result.num_inliers << "\n"
            << "transformation:\n" << result.T_target_source.matrix() << "\n";
}
