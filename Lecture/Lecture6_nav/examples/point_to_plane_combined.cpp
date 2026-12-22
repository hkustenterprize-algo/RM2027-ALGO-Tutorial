#include <iostream>
#include <vector>

#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/features/normal_3d.h>
#include <pcl/common/io.h>
#include <pcl/registration/icp.h>

#include <small_gicp/registration/registration_helper.hpp>
#include <small_gicp/pcl/pcl_registration.hpp>

int main(int argc, char **argv) {
  if (argc != 3) {
    std::cerr << "Usage: " << argv[0] << " source.pcd target.pcd\n";
    return 1;
  }

  // 为类型起“外号”
  // pcl::PointCloud是一个模板，可以装各种不同的点，这里装pcl::PointXYZ
  // pcl::PointXYZ是最简单的点，只有XYZ三个座标，没有任何其他信息
  using Cloud = pcl::PointCloud<pcl::PointXYZ>;
  // 创建三个新的空点云
  // pcl::PointCloud<pcl::PointXYZ>::Ptr 是指向这个类型点云的指针，PCL库定义了这个“外号”方便使用
  Cloud::Ptr source(new Cloud), target(new Cloud), aligned(new Cloud);

  // 从PCD文件里面加载点云
  // PCD是一个常见的装点云数据的文件格式
  if (pcl::io::loadPCDFile(argv[1], *source) < 0 ||
      pcl::io::loadPCDFile(argv[2], *target) < 0)
    return 1;

  // Estimate normals for PCL's point-to-plane ICP interface.
  pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> normal_estimation;
  pcl::PointCloud<pcl::Normal>::Ptr source_normals(new pcl::PointCloud<pcl::Normal>);
  pcl::PointCloud<pcl::Normal>::Ptr target_normals(new pcl::PointCloud<pcl::Normal>);
  pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
  normal_estimation.setSearchMethod(tree);
  normal_estimation.setKSearch(20);
  normal_estimation.setInputCloud(source);
  normal_estimation.compute(*source_normals);
  normal_estimation.setInputCloud(target);
  normal_estimation.compute(*target_normals);

  pcl::PointCloud<pcl::PointNormal>::Ptr source_with_normals(new pcl::PointCloud<pcl::PointNormal>);
  pcl::PointCloud<pcl::PointNormal>::Ptr target_with_normals(new pcl::PointCloud<pcl::PointNormal>);
  pcl::concatenateFields(*source, *source_normals, *source_with_normals);
  pcl::concatenateFields(*target, *target_normals, *target_with_normals);

  pcl::IterativeClosestPointWithNormals<pcl::PointNormal, pcl::PointNormal> icp;
  pcl::PointCloud<pcl::PointNormal> aligned_with_normals;
  icp.setInputSource(source_with_normals);
  icp.setInputTarget(target_with_normals);
  icp.align(aligned_with_normals);

  std::cout << "PCL:\n";
  std::cout << "Converged: " << std::boolalpha << icp.hasConverged() << '\n' // 优化是否收敛
            << "Fitness score: " << icp.getFitnessScore() << '\n' // 完成后的代价函数值
            << "Transformation:\n" << icp.getFinalTransformation() << '\n'; // 配准得到的位姿变换
  
  // small_gicp原生直接使用std::vector
  std::vector<Eigen::Vector3d> source_vector, target_vector;
  for (const auto &p : *source) source_vector.emplace_back(p.x, p.y, p.z);
  for (const auto &p : *target) target_vector.emplace_back(p.x, p.y, p.z);

  small_gicp::RegistrationSetting setting;
  setting.registration_type = small_gicp::RegistrationType::PLANE_ICP;
  // 使用初始位姿为没有旋转+零位移（Eigen::Isometry3d::Identity()），
  // 和setting里面配置的设置，
  // 让small_gicp用ICP配准两个点云
  auto result = small_gicp::align(target_vector, source_vector, Eigen::Isometry3d::Identity(), setting);

  std::cout << "small_gicp:\n";
  std::cout << "Converged: " << std::boolalpha << result.converged << '\n'
            << "Error: " << result.error << '\n'
            << "Transformation:\n" << result.T_target_source.matrix() << '\n';

  // small_gicp也提供了一个类似PCL的API
  // 创建small_gicp的ICP配准算法对象
  small_gicp::RegistrationPCL<pcl::PointXYZ, pcl::PointXYZ> small_icp;
  small_icp.setRegistrationType("PLANE_ICP");
  small_icp.setInputSource(source);
  small_icp.setInputTarget(target);
  small_icp.align(*aligned);

  std::cout << "small_gicp PCL:\n";
  std::cout << "Converged: " << std::boolalpha << small_icp.hasConverged() << '\n'
            << "Fitness score: " << small_icp.getFitnessScore() << '\n'
            << "Transformation:\n" << small_icp.getFinalTransformation() << '\n';
}
