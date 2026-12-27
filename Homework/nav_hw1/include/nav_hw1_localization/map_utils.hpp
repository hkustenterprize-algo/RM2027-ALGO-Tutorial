#pragma once

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace hw6 {

/// 从 PGM 图像加载的静态占据地图。
///
/// `occupancy` 按行优先存储，图像原点位于左下角，与
/// nav_msgs/OccupancyGrid 一致。每个值只能是 0（空闲）或 100（占据）。
struct MapData {
  int width = 0;
  int height = 0;
  double resolution = 0.05;
  double origin_x = 0.0;
  double origin_y = 0.0;
  std::vector<int8_t> occupancy;

  bool inBounds(int col, int row) const {
    return col >= 0 && row >= 0 && col < width && row < height;
  }

  bool isOccupied(int col, int row) const {
    return !inBounds(col, row) ||
           occupancy[static_cast<size_t>(row) * width + col] >= 50;
  }

  bool isFreeCell(int col, int row) const {
    return inBounds(col, row) && !isOccupied(col, row);
  }

  bool worldToCell(double x, double y, int &col, int &row) const {
    col = static_cast<int>(std::floor((x - origin_x) / resolution));
    row = static_cast<int>(std::floor((y - origin_y) / resolution));
    return inBounds(col, row);
  }

  Eigen::Vector2d cellCenter(int col, int row) const {
    return {origin_x + (static_cast<double>(col) + 0.5) * resolution,
            origin_y + (static_cast<double>(row) + 0.5) * resolution};
  }

  bool isFree(double x, double y) const {
    int col = 0;
    int row = 0;
    return worldToCell(x, y, col, row) && isFreeCell(col, row);
  }
};

/// 加载二值 PGM 地图。PGM 约定为 0 = 障碍、255 = 空闲，
/// 与本作业使用的地图一致。
MapData loadMapPGM(const std::string &path, double resolution, double origin_x,
                   double origin_y);

/// 构建地图的三维世界点云。
///
/// * 空闲栅格在 z = 0 处贡献一个地面点，
/// * 仅与空闲栅格 8 邻接的表面占据栅格贡献从 z = 0 到 wall_height 的竖直墙柱，
/// * 内部占据栅格（八个邻域内没有空闲栅格）不采样，
/// * 地图边界上的占据栅格只要与空闲栅格 8 邻接，也按同样方式采样。
pcl::PointCloud<pcl::PointXYZ>::Ptr
buildMapPointCloud(const MapData &map, double wall_height, double wall_step);

} // namespace hw6
