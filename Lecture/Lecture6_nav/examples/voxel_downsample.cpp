#include <iostream>

#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

int main(int argc, char **argv) {
  if (argc != 4) {
    std::cerr << "Usage: " << argv[0]
              << " input.pcd output.pcd leaf_size\n";
    return 1;
  }

  using Cloud = pcl::PointCloud<pcl::PointXYZ>;
  Cloud::Ptr input(new Cloud), output(new Cloud);
  // 加载点云
  if (pcl::io::loadPCDFile(argv[1], *input) < 0)
    return 1;

  const float voxel_size = std::stof(argv[3]);
  pcl::VoxelGrid<pcl::PointXYZ> voxel_grid;
  voxel_grid.setInputCloud(input);
  // 设置体素为一个voxel_size x voxel_size x voxel_size的正方体
  voxel_grid.setLeafSize(voxel_size, voxel_size, voxel_size);
  // 进行体素降采样，把结果放在output里面
  voxel_grid.filter(*output);

  if (pcl::io::savePCDFileBinary(argv[2], *output) < 0) {
    return 1;
  } else {
    return 0;
  }
}
