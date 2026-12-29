# nav_hw1 导航作业：仿真、GICP 定位与 map -> odom 修正

这个包包含一个仿真节点和一个定位作业节点：

- 仿真节点发布静态地图、1 Hz 累积点云、真实位姿，以及一个会缓慢漂移的模拟里程计。
- 定位节点用 GICP 把累积点云定位到静态地图，得到 `map -> base_link`；再结合仿真给出的 `odom -> base_link` 计算并发布 `map -> odom`。

包名是 `nav_hw1_localization`。作业需要你在 `src/localization_node.cpp` 中完成地图加载、GICP、TF 查询和 `map -> odom` 修正。

> **作业速查**：需要查阅 `PointCloud2`、`tf2` 广播/查询、`nav_msgs/msg/Odometry`、`sensor_msgs/msg/Imu` 与 `Livox CustomMsg` 的完整字段与 C++ 收发模板，请直接看 [Nav T1 速查手册：导航 ROS 2 常用消息与接口](https://ojpdd9jtok6u.jp.larksuite.com/wiki/BqNBwgtiUizp22k8T8WjpjVGpGc)。

## 目录结构

| 文件 | 作用 |
| --- | --- |
| `src/simulation_node.cpp` | 已完成。生成地图点云、运动轨迹、1 Hz 累积点云、真实位姿和模拟里程计。 |
| `src/localization_node.cpp` | 作业骨架。需要实现地图加载、预处理、GICP、TF 和 `map -> odom` 计算。 |
| `include/nav_hw1_localization/map_utils.hpp`、`src/map_utils.cpp` | 地图加载和 3D 地图点云构建。 |
| `launch/nav_hw1_localization.launch.py` | 启动仿真、定位节点和 RViz。 |
| `config/nav_hw1.yaml` | 仿真和定位参数。 |
| `rviz/nav_hw1_localization.rviz` | 默认 RViz 配置。 |
| `map/` | 300 × 300 的静态障碍地图及其元数据。 |

## 仿真工作原理

### 地图和地图点云

地图是 300 × 300 个 0.05 m 的栅格，左下角在 `map` 坐标系中的位置是 `(-7.5, -0.5)`（见 `map/map.yaml`）。

地图点云的采样方式如下：

- 每个空闲栅格在 `z = 0` 处生成一个地面点。
- 只有与空闲栅格 8 邻接的占据栅格才会生成墙柱，墙柱从 `z = 0` 到 `z = 5`，每隔 `0.2 m` 采样一次。内部占据栅格不采样。
- 地图方形边界属于占据区域，其中与空闲栅格 8 邻接的边界栅格同样会生成墙柱。

默认地图点云共有 142,538 个点。

### 运动轨迹和传感器

仿真启动后会先静止 `warmup_period`（默认 `1 s`）。在这段时间里累积雷达点云、真实位姿和模拟里程计仍然持续发布，只是机器人保持初始位姿不动，让定位节点有时间完成发现、订阅和初始化。`warmup_period = 0` 时直接开始运动。

机器人每隔 `timer_period = 1 s` 在当前路点附近按高斯分布采样一个新路点（`σxy = 0.25 m`，`σyaw = 0.5 rad`），只接受空闲栅格中的位置。机器人不会在路点之间瞬移，而是在相邻路点之间连续运动：

- 位移和偏航角用三次 Hermite 插值。
- 段端点的一阶导数由最近 4 个路点做单边三次差分估计，因此插值只使用当前时刻以前的信息。
- 从这段连续轨迹求一阶、二阶导数，就得到仿真时刻的“真实”速度和角速度。

雷达的发布方式：

- 仿真节点内部以 **5 Hz、每帧 400 点**生成原始扫描，但不发布原始扫描；这些扫描在内部累积，用于生成 1 Hz 累积点云。
- 累积雷达点云 `/simulation/scan_accumulated`：在内部累积 5 条原始扫描，共 **2000 个点**，以 **1 Hz** 发布，坐标系 `base_link`。累积时会把每个点从它被观测时的机体系变换到发布时刻的机体系。定位节点使用这个话题。

这里有意不模拟点云的运动畸变（point cloud motion compensation）：仿真里的每一帧扫描都是在同一个瞬时位姿下生成的，点云消息里也没有逐点时间戳。真实雷达在一帧采集期间机器人会运动，需要结合 IMU/里程计和逐点时间戳把点云去畸变；本作业为了简化代码，直接给出无畸变点云，所以定位节点不需要实现去畸变。

模拟里程计：

- 仿真节点对真实的**机体系速度和偏航角速度**积分，得到一条会缓慢漂移的里程计轨迹，以 **100 Hz** 发布。
- 速度噪声标准差为 `0.1 m/s`，对应协方差 `0.1^2 = 0.01`；偏航角速度噪声标准差为 `1 deg/s`，对应协方差 `(1 deg/s in rad)^2 ≈ 0.0003`。两者都是零均值高斯噪声，所以里程计误差会随着时间缓慢累积。
- 发布 `nav_msgs/msg/Odometry` 话题 `/odometry`，同时发布 `odom -> base_link` TF。`odom` 和 `map` 的初始原点一致，因此开始运行时两条轨迹基本重合，之后模拟里程计逐渐偏离真实位姿。
- 定位节点通过 `odom -> base_link` 得到里程计位姿，用静态地图的 GICP 结果计算 `map -> odom`。这样导航查询 `map -> base_link` 时，可以在低频把里程计的漂移拉回地图。

机器人的固定高度是 `z = 0.3 m`。初始位姿为 `(0, 0, 0)`，位于 R 图形下方走廊中的一个空闲栅格内。

### 发布的话题

| 话题 | 类型 | 坐标系 | 含义 |
| --- | --- | --- | --- |
| `/map` | `nav_msgs/msg/OccupancyGrid` | `map` | 完整的二维障碍地图。 |
| `/map_cloud` | `sensor_msgs/msg/PointCloud2` | `map` | 3D 地图点云。 |
| `/simulation/scan_accumulated` | `sensor_msgs/msg/PointCloud2` | `base_link` | 1 Hz、每帧 2000 点的累积点云。 |
| `/odometry` | `nav_msgs/msg/Odometry` | `odom` | 100 Hz 模拟里程计，包含缓慢漂移。 |
| `/simulation/true_pose` | `visualization_msgs/msg/Marker` | `map` | 真实位姿箭头。 |
| `/gt_path` | `nav_msgs/msg/Path` | `map` | 真实轨迹（RViz 白线）。 |
| `/odom_path` | `nav_msgs/msg/Path` | `map` | 纯模拟里程计轨迹（RViz 红线，用于直观对比漂移）。 |
| `/tf` | `tf2_msgs/msg/TFMessage` | — | 仿真发布 `odom -> base_link`，定位节点发布 `map -> odom`。 |

## 依赖

已在 ROS 2 Jazzy、PCL 1.14、Eigen 3.4 和 `small_gicp` 1.0.0 下测试。

```bash
sudo apt install \
  ros-jazzy-pcl-conversions ros-jazzy-tf2-ros ros-jazzy-rviz2 \
  ros-jazzy-nav-msgs ros-jazzy-visualization-msgs \
  libpcl-dev libeigen3-dev
```

`small_gicp` 需要从源码安装：

```bash
git clone https://github.com/koide3/small_gicp.git
cd small_gicp
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF -DBUILD_BENCHMARKS=OFF
make -j"$(nproc)"
sudo make install
sudo ldconfig
```

## 构建与运行

把整个 `nav_hw1` 目录放进 colcon 工作空间：

```bash
mkdir -p ~/ros2_ws/src
ln -s /absolute/path/to/Homework/nav_hw1 ~/ros2_ws/src/nav_hw1_localization

cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select nav_hw1_localization --symlink-install
source install/setup.bash
```

运行：

```bash
ros2 launch nav_hw1_localization nav_hw1_localization.launch.py
# 无界面运行时可以关闭 RViz：
ros2 launch nav_hw1_localization nav_hw1_localization.launch.py rviz:=false
```

启动后 TF 树是：

```text
map --(定位节点, 低频 GICP)--> odom --(仿真里程计, 100 Hz)--> base_link
```

仿真的 `odom -> base_link` 会缓慢漂移；定位节点用静态地图的 GICP 结果和这个里程计位姿计算：

$$
T_{\text{map},\text{odom}} = T_{\text{map},\text{base}} \cdot T_{\text{odom},\text{base}}^{-1}
$$

其中 $T_{\text{map},\text{base}}$ 是静态地图 GICP 的估计，$T_{\text{odom},\text{base}}$ 来自仿真的 `odom -> base_link` TF。模拟里程计漂移后，`map -> odom` 不再保持单位变换，从而在低频修正 `map -> base_link`。

不使用 RViz 时，可以用下面的命令检查仿真数据：

```bash
ros2 topic hz /simulation/scan_accumulated     # 约 1 Hz
ros2 topic echo --once /simulation/scan_accumulated --field width  # 2000
ros2 topic hz /odometry                        # 约 100 Hz
ros2 run tf2_ros tf2_echo odom base_link
```

## 作业：基于 GICP 的定位与 map -> odom 修正

打开 `src/localization_node.cpp`，按照 TODO 注释完成代码。

### 1. 构造函数：加载并预处理地图点云

使用提供的辅助函数：

```cpp
hw6::MapData map = hw6::loadMapPGM(map_file_, resolution_, origin_x_, origin_y_);
auto map_pcl = hw6::buildMapPointCloud(map, wall_height_, wall_sample_step_);
```

把点复制到 `std::vector<Eigen::Vector3d>`，构造 `small_gicp::PointCloud`，然后在构造函数中只做一次预处理：

```cpp
target_cloud_ = std::make_shared<small_gicp::PointCloud>(points);
target_cloud_ = small_gicp::voxelgrid_sampling(*target_cloud_, target_voxel_size_);
target_tree_ = std::make_shared<small_gicp::KdTree<small_gicp::PointCloud>>(target_cloud_);
small_gicp::estimate_covariances(*target_cloud_, *target_tree_, num_neighbors_);
```

地图点云是 GICP 的 target。K-d 树和每个点的协方差会用于最近邻搜索和分布到分布的匹配。

### 2. 构造函数：TF 发布器和监听器（框架已预初始化）

定位节点固定发布 `map -> odom`，仿真固定发布 `odom -> base_link`；不需要切换模式。

- 创建 `tf2_ros::TransformBroadcaster`。
- 创建 `tf2_ros::Buffer` 和 `tf2_ros::TransformListener`，用于查询仿真的 `odom -> base_link`。
- 初始化 `last_map_to_odom_` 为单位变换并发布 `map -> odom`。

相关 TODO 注释已经在 `localization_node.cpp` 中给出。

### 3. 回调函数：GICP 和 map -> odom

对每个累积扫描（`/simulation/scan_accumulated`，1 Hz、2000 点）：

1. 用 `pcl::fromROSMsg` 把消息转成 PCL 点云。
2. 转成 `small_gicp::PointCloud`，用 `small_gicp::voxelgrid_sampling` 降采样，再估计协方差。
3. 选择 GICP 初始猜测：
   - 默认使用上一帧 `current_pose_`；
   - 也可以先查询 `odom -> base_link`，用上一时刻的 `map -> odom` 和当前里程计位姿预测 `last_map_to_odom_ * odom_to_base`。在 `pose_std_yaw` 很大、机器人快速转向时，这个初值比只依赖 1 Hz 的上一帧位姿更可靠。
4. 运行 GICP：

   ```cpp
   auto result = registration_.align(
       *target_cloud_, *source_cloud_, *target_tree_, initial_guess);
   ```

   `result.T_target_source` 就是估计出的 `map -> base_link` 变换。`result.converged` 为真时更新 `current_pose_`。
5. 查询 `odom -> base_link`，计算：

   $$
   T_{\text{map},\text{odom}} = T_{\text{map},\text{base}} \cdot T_{\text{odom},\text{base}}^{-1}
   $$

   然后发布 `map -> odom`。TF 查询失败时沿用上一次 `map -> odom`。
6. 不要每次回调都把 `current_pose_` 重置为单位矩阵；上一次的估计是下一次扫描的初始值。

### 预期结果与测试

- 启动后 RViz 中能看到二维地图、3D 地图点云、绿色真实位姿箭头、橙色累积扫描和蓝色的模拟里程计。
- 定位节点会打印 GICP 的收敛状态、内点数量和估计位姿。
- 累积扫描应贴合地图的地面和墙面。
- TF 树应包含 `map -> odom -> base_link`。随着模拟里程计缓慢漂移，`map -> odom` 会逐渐偏离单位变换，而 `map -> base_link` 仍应跟随绿色真实位姿箭头。
- 可以在另一个终端中查看 TF：

  ```bash
  source ~/ros2_ws/install/setup.bash
  ros2 run tf2_ros tf2_echo map base_link
  ros2 run tf2_ros tf2_echo map odom
  ros2 run tf2_ros tf2_echo odom base_link
  ```

  启动命令后需要等待下一次 1 Hz 累积扫描。默认参数下，`map -> base_link` 的位置误差通常约为几厘米，偏航误差小于 0.05 rad。

## 排查问题

- **RViz 中没有 `map -> base_link`**：确认定位节点发布了 `map -> odom`，并且仿真节点发布了 `odom -> base_link`。检查 `tf2_echo map odom` 和 `tf2_echo odom base_link`。
- **定位不准**：确认 `localization_node` 订阅的是 `/simulation/scan_accumulated`，并且 target 地图点云已经完成了降采样和协方差估计。
- **`map -> odom` 一直是单位变换**：检查是否正确查询了 `odom -> base_link`，以及是否使用了 `T_map_odom = T_map_base * T_odom_base^{-1}`。
- **构建找不到 small_gicp**：用 `sudo make install` 安装在找到它的前缀（默认 `/usr/local`），执行 `sudo ldconfig`，然后重新构建。
- **RViz 中某些点云或 TF 显示不出来**：检查对应节点是否已经发布对应话题，以及 RViz 的 Fixed Frame 是否为 `map`。
