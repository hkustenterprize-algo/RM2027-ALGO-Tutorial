#include <iostream>

#include <pcl/filters/voxel_grid.h> // PCL 体素网格降采样滤波器
#include <pcl/io/pcd_io.h>          // 读写 .pcd 点云文件
#include <pcl/point_types.h>        // pcl::PointXYZ 点类型

int main(int argc, char **argv) {
  if (argc != 4) {
    std::cerr << "Usage: " << argv[0] << " input.pcd output.pcd leaf_size\n";
    return 1;
  }

  // 1. 创建输入、输出点云（Cloud::Ptr 是 PCL 提供的智能指针别名）并加载 .pcd 文件
  using Cloud = pcl::PointCloud<pcl::PointXYZ>;
  Cloud::Ptr input(new Cloud), output(new Cloud);
  if (pcl::io::loadPCDFile(argv[1], *input) < 0) {
    return 1;
  }

  // 2. 体素降采样：把三维空间切成边长为 voxel_size 的小正方体，每个体素只保留质心 1 个点
  const float voxel_size = std::stof(argv[3]);
  pcl::VoxelGrid<pcl::PointXYZ> voxel_grid;
  voxel_grid.setInputCloud(input);
  voxel_grid.setLeafSize(voxel_size, voxel_size, voxel_size);
  voxel_grid.filter(*output);

  // 3. 打印降采样前后的点数对比，并保存结果
  std::cout << "Downsampled: " << input->size() << " -> " << output->size()
            << " points (leaf_size = " << voxel_size << " m)\n";
  return pcl::io::savePCDFileBinary(argv[2], *output) < 0 ? 1 : 0;
}
