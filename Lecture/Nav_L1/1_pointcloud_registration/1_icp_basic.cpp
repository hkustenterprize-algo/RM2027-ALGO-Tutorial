#include <algorithm>
#include <cmath>
#include <iostream>
#include <string>
#include <vector>

#include <Eigen/Geometry>                                // 旋转、平移等 3D 刚体变换（Isometry3d / AngleAxisd）
#include <pcl/common/transforms.h>                       // pcl::transformPointCloud：把配准结果作用到点云上
#include <pcl/io/pcd_io.h>                               // 读写 .pcd 点云文件
#include <pcl/point_types.h>                             // pcl::PointXYZ 点类型定义
#include <small_gicp/registration/registration_helper.hpp> // small_gicp 高层配准入口（一行调用 ICP / PLANE_ICP / GICP）

// argc：命令行参数总数（包含程序名本身）；argv：各参数字符串数组
// 例如 "./build/1_icp_basic src.pcd tgt.pcd --type plane" 中：
//   argv[0] = "./build/1_icp_basic"（程序路径）
//   argv[1] = "src.pcd"（源点云），argv[2] = "tgt.pcd"（目标点云），后续为可选参数
int main(int argc, char **argv) {
  // 至少需要 3 个参数（程序名 + source.pcd + target.pcd），否则打印用法并退出
  if (argc < 3) {
    std::cerr << "Usage: " << argv[0]
              << " source.pcd target.pcd [--type icp|plane|gicp] [--init-yaw <deg>]\n";
    return 1;
  }

  // 1. 解析可选命令行参数：默认算法为普通 ICP，默认初始位姿为单位阵（无旋转、零平移）
  small_gicp::RegistrationSetting setting;
  setting.type = small_gicp::RegistrationSetting::ICP;
  Eigen::Isometry3d init_T = Eigen::Isometry3d::Identity();

  // 从 argv[3] 开始，按“选项名 + 参数值”成对读取（每次步进 2，i + 1 < argc 防止越界）
  for (int i = 3; i + 1 < argc; i += 2) {
    std::string opt = argv[i];
    if (opt == "--type") {
      std::string mode = argv[i + 1];
      if (mode == "plane")     setting.type = small_gicp::RegistrationSetting::PLANE_ICP;
      else if (mode == "gicp") setting.type = small_gicp::RegistrationSetting::GICP;
    } else if (opt == "--init-yaw") {
      // std::stod 将字符串转为 double；故意偏转初始航向角，演示 ICP 卡死在错误局部最优
      double yaw_deg = std::stod(argv[i + 1]);
      init_T.linear() = Eigen::AngleAxisd(yaw_deg * M_PI / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      std::cout << "[Init guess] yaw offset = " << yaw_deg << " deg\n";
    }
  }

  // 2. 用 PCL 从 .pcd 文件读取源点云（source）和目标点云（target）
  //    pcl::PointXYZ 是最基础的点类型，只包含 (x, y, z) 三个三维坐标
  pcl::PointCloud<pcl::PointXYZ> source_pcl, target_pcl;
  if (pcl::io::loadPCDFile(argv[1], source_pcl) < 0 ||
      pcl::io::loadPCDFile(argv[2], target_pcl) < 0) {
    return 1;
  }

  // 3. 转换为 small_gicp 原生接口直接接收的 std::vector<Eigen::Vector3d>
  std::vector<Eigen::Vector3d> source, target;
  for (const auto &p : source_pcl) source.emplace_back(p.x, p.y, p.z);
  for (const auto &p : target_pcl) target.emplace_back(p.x, p.y, p.z);

  // 4. 调用 small_gicp 高层入口，将 source 对齐到 target（内部自动建树与估计法向量/协方差）
  auto result = small_gicp::align(target, source, init_T, setting);

  // 5. 提取平移和 Z-Y-X 欧拉角（yaw / pitch / roll，单位：度），直观对照真值
  const Eigen::Vector3d t = result.T_target_source.translation();
  const Eigen::Matrix3d R = result.T_target_source.linear();
  const double yaw   = std::atan2(R(1, 0), R(0, 0)) * 180.0 / M_PI;
  const double pitch = std::asin(std::clamp(-R(2, 0), -1.0, 1.0)) * 180.0 / M_PI;
  const double roll  = std::atan2(R(2, 1), R(2, 2)) * 180.0 / M_PI;

  std::cout << "Converged: " << std::boolalpha << result.converged << "\n"
            << "Error: " << result.error << "\n"
            << "Translation (x, y, z) [m]: " << t.transpose() << "\n"
            << "Euler (yaw, pitch, roll) [deg]: " << yaw << ", " << pitch << ", " << roll << "\n";

  // 6. 将对齐后的 source 点云保存到 /tmp/aligned.pcd，供 view_pcd.py 可视化对比
  pcl::PointCloud<pcl::PointXYZ> aligned_pcl;
  pcl::transformPointCloud(source_pcl, aligned_pcl, result.T_target_source.matrix().cast<float>());
  pcl::io::savePCDFileASCII("/tmp/aligned.pcd", aligned_pcl);
}
