#include "nav_hw1_localization/map_utils.hpp"

#include <algorithm>
#include <cmath>
#include <cctype>
#include <fstream>
#include <stdexcept>

namespace hw6 {

namespace {

std::string nextToken(std::istream& input) {
  char c = 0;
  while (input.get(c)) {
    if (c == '#') {
      std::string ignored;
      std::getline(input, ignored);
      continue;
    }
    if (std::isspace(static_cast<unsigned char>(c))) {
      continue;
    }

    std::string token(1, c);
    while (input.get(c) && !std::isspace(static_cast<unsigned char>(c))) {
      if (c == '#') {
        std::string ignored;
        std::getline(input, ignored);
        break;
      }
      token.push_back(c);
    }
    return token;
  }
  return {};
}

bool touchesFreeCell(const MapData& map, int col, int row) {
  for (int row_offset = -1; row_offset <= 1; ++row_offset) {
    for (int col_offset = -1; col_offset <= 1; ++col_offset) {
      if (row_offset == 0 && col_offset == 0) {
        continue;
      }
      if (map.isFreeCell(col + col_offset, row + row_offset)) {
        return true;
      }
    }
  }
  return false;
}

}  // 命名空间

MapData loadMapPGM(const std::string& path, double resolution, double origin_x, double origin_y) {
  std::ifstream input(path, std::ios::binary);
  if (!input) {
    throw std::runtime_error("Failed to open map file: " + path);
  }

  const std::string magic = nextToken(input);
  if (magic != "P5") {
    throw std::runtime_error("Only binary PGM (P5) maps are supported: " + path);
  }

  const int width = std::stoi(nextToken(input));
  const int height = std::stoi(nextToken(input));
  const int max_value = std::stoi(nextToken(input));
  if (width <= 0 || height <= 0 || max_value <= 0 || max_value > 255) {
    throw std::runtime_error("Invalid PGM header in " + path);
  }

  std::vector<unsigned char> raw(static_cast<size_t>(width) * height);
  input.read(reinterpret_cast<char*>(raw.data()), static_cast<std::streamsize>(raw.size()));
  if (!input) {
    throw std::runtime_error("PGM file is truncated: " + path);
  }

  MapData map;
  map.width = width;
  map.height = height;
  map.resolution = resolution;
  map.origin_x = origin_x;
  map.origin_y = origin_y;
  map.occupancy.resize(raw.size());

  // PGM 的行从上到下排列；OccupancyGrid 的行从地图左下角开始。
  for (int top_row = 0; top_row < height; ++top_row) {
    const int bottom_row = height - 1 - top_row;
    for (int col = 0; col < width; ++col) {
      const unsigned char pixel = raw[static_cast<size_t>(top_row) * width + col];
      map.occupancy[static_cast<size_t>(bottom_row) * width + col] =
          (pixel < max_value / 2) ? static_cast<int8_t>(100) : static_cast<int8_t>(0);
    }
  }

  return map;
}

pcl::PointCloud<pcl::PointXYZ>::Ptr buildMapPointCloud(const MapData& map, double wall_height, double wall_step) {
  if (wall_step <= 0.0) {
    throw std::invalid_argument("wall_step must be positive");
  }

  auto cloud = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();

  size_t free_count = 0;
  size_t surface_count = 0;
  for (int row = 0; row < map.height; ++row) {
    for (int col = 0; col < map.width; ++col) {
      if (map.isOccupied(col, row)) {
        if (touchesFreeCell(map, col, row)) {
          ++surface_count;
        }
      } else {
        ++free_count;
      }
    }
  }
  const size_t wall_levels = static_cast<size_t>(std::floor(wall_height / wall_step)) + 1;
  cloud->points.reserve(free_count + surface_count * (wall_levels + 1));

  for (int row = 0; row < map.height; ++row) {
    for (int col = 0; col < map.width; ++col) {
      const Eigen::Vector2d center = map.cellCenter(col, row);
      if (map.isOccupied(col, row)) {
        // 只采样与空闲栅格 8 邻接的表面占据栅格，内部占据栅格不生成墙柱。
        if (!touchesFreeCell(map, col, row)) {
          continue;
        }
        const double step = wall_step;
        for (double z = 0.0; z <= wall_height + 1e-9; z += step) {
          cloud->points.emplace_back(static_cast<float>(center.x()), static_cast<float>(center.y()),
                                     static_cast<float>(std::min(z, wall_height)));
        }
        // 即使 wall_height 不是 wall_step 的整数倍，也要确保墙顶被采样到。
        if (std::fmod(wall_height, wall_step) > 1e-9) {
          cloud->points.emplace_back(static_cast<float>(center.x()), static_cast<float>(center.y()),
                                     static_cast<float>(wall_height));
        }
      } else {
        cloud->points.emplace_back(static_cast<float>(center.x()), static_cast<float>(center.y()), 0.0F);
      }
    }
  }

  cloud->width = static_cast<uint32_t>(cloud->points.size());
  cloud->height = 1;
  cloud->is_dense = true;
  return cloud;
}

}  // 命名空间 hw6
