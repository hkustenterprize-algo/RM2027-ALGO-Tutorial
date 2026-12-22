#include <iostream>

#include <pcl/io/pcd_io.h>
#include <pcl/octree/octree_search.h>
#include <pcl/point_types.h>

int main(int argc, char **argv) {
  if (argc != 2) {
    std::cerr << "Usage: " << argv[0] << " cloud.pcd\n";
    return 1;
  }

  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
  // 加载点云
  if (pcl::io::loadPCDFile(argv[1], *cloud) < 0)
    return 1;

  // 使用八元树的点云搜索对象
  pcl::octree::OctreePointCloudSearch<pcl::PointXYZ> octree(0.1f);
  octree.setInputCloud(cloud);
  // 把点云加入八元树
  octree.addPointsFromInputCloud();

  // 我们想找点云里面，最靠近query的点
  pcl::PointXYZ query;
  query.x = 1.0f;
  query.y = 2.0f;
  query.z = 3.0f;

  // 它的API支持一次寻找最近的K个点，我们这里只找一个
  std::vector<int> indices(1);
  std::vector<float> squared_distances(1);
  // 搜索最近的点
  // 这个函数的回传值是找到了多少个点，找到的点的索引放在indices里面，平方距离放在squared_distances里面
  if (octree.nearestKSearch(query, 1, indices, squared_distances) == 0)
    return 1;

  // cloud->at(indices[0]) 提取点云里面第indices[0]个点
  std::cout << "Nearest point: " << cloud->at(indices[0])
            << "\nSquared distance: " << squared_distances[0] << '\n';
}
