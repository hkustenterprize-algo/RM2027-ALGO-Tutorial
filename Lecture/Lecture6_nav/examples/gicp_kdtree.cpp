#include <iostream>

#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/registration/gicp.h>
#include <pcl/search/kdtree.h>

int main(int argc, char **argv) {
  if (argc != 3)
    return 1;

  using Cloud = pcl::PointCloud<pcl::PointXYZ>;
  Cloud::Ptr source(new Cloud), target(new Cloud), aligned(new Cloud);
  pcl::io::loadPCDFile(argv[1], *source);
  pcl::io::loadPCDFile(argv[2], *target);

  // GICP 的 target 最近邻搜索交给 K-d 树
  pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(
      new pcl::search::KdTree<pcl::PointXYZ>);

  pcl::GeneralizedIterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> gicp;
  gicp.setSearchMethodTarget(tree);       // 默认会缓存 target 树
  gicp.setCorrespondenceRandomness(20);   // 估计局部协方差的邻居数
  gicp.setMaximumIterations(50);
  gicp.setInputSource(source);
  gicp.setInputTarget(target);

  gicp.align(*aligned, Eigen::Matrix4f::Identity());
  std::cout << "converged: " << gicp.hasConverged() << "\n"
            << "fitness: " << gicp.getFitnessScore() << "\n"
            << gicp.getFinalTransformation() << "\n";
}
