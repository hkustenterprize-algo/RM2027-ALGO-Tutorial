# hw6 导航作业：仿真、GICP 定位与 IKFoM 里程计

这个包同时包含作业的两个部分，并共用同一个仿真节点：

- **第一部分**：用 GICP 把累积的点云定位到静态地图中。
- **第二部分**：用 IMU 预积分和滑动窗口局部点云地图的 GICP 配准，实现一个基于 IKFoM 的里程计节点。

包名是 `hw6_localization`。地图、仿真、配置、RViz 配置、两个作业节点和三种启动方式都在同一个包里。

## 目录结构

| 文件 | 作用 |
| --- | --- |
| `src/simulation_node.cpp` | 已完成。生成地图点云、运动轨迹、5 Hz 点云、1 Hz 累积点云和 20 Hz IMU。 |
| `src/localization_node.cpp` | 第一部分的作业骨架。需要实现地图加载、预处理、GICP 和 TF 发布。 |
| `src/odometry_node.cpp` | 第二部分的作业骨架。需要实现订阅/发布、IMU 预积分、IKFoM 更新和 GICP 配准。 |
| `include/hw6_localization/map_utils.hpp`、`src/map_utils.cpp` | 地图加载和 3D 地图点云构建。 |
| `include/hw6_localization/odometry_model.hpp` | 第二部分的 IKFoM 状态流形、过程模型、雅可比和观测模型。 |
| `include/hw6_localization/imu_preintegration.hpp` | IMU 预积分 delta 的辅助类。 |
| `include/IKFoM/` | 内置的 IKFoM 头文件（附带其原始许可证）。 |
| `launch/hw6_localization.launch.py` | 启动仿真、第一部分的定位节点和 RViz（`map -> base_link`）。 |
| `launch/hw6_odometry.launch.py` | 启动仿真、第二部分的里程计节点和 RViz（`map -> base_link`）。 |
| `launch/hw6_combined.launch.py` | 同时启动定位节点和里程计节点，使用经典 `map -> odom -> base_link` TF 树。 |
| `config/hw6.yaml` | 仿真、定位和里程计的参数，包括 `local_map_frames`、`q`、`r_lidar` 和 `r_imu`。 |
| `rviz/` | 第一、第二部分默认的 RViz 配置。 |
| `map/` | 300 × 300 的静态障碍地图及其元数据。 |

## 仿真工作原理

### 地图和地图点云

地图是 300 × 300 个 0.05 m 的栅格，左下角在 `map` 坐标系中的位置是 `(-7.5, -0.5)`（见 `map/map.yaml`）。

地图点云的采样方式如下：

- 每个空闲栅格在 `z = 0` 处生成一个地面点。
- 只有与空闲栅格 8 邻接的占据栅格才会生成墙柱，墙柱从 `z = 0` 到 `z = 5`，每隔 `0.2 m` 采样一次。内部占据栅格不采样。
- 地图方形边界属于占据区域，其中与空闲栅格 8 邻接的边界栅格同样会生成墙柱。

默认地图点云共有 142,538 个点。

### 运动轨迹、雷达和 IMU

仿真启动后会先静止 `warmup_period`（默认 `1 s`）。在这段时间里雷达、累积雷达点云和 IMU 仍然持续发布，只是机器人保持初始位姿不动，让定位/里程计节点有时间完成发现、订阅和初始化。`warmup_period = 0` 时直接开始运动。

机器人每隔 `timer_period = 1 s` 在当前路点附近按高斯分布采样一个新路点（`σxy = 0.25 m`，`σyaw = 0.5 rad`），只接受空闲栅格中的位置。机器人不会在路点之间瞬移，而是在相邻路点之间连续运动：

- 位移和偏航角用三次 Hermite 插值。
- 段端点的一阶导数由最近 4 个路点做单边三次差分估计，因此插值只使用当前时刻以前的信息。
- 从这段连续轨迹求一阶、二阶导数，就得到仿真时刻的“真实”角速度和线加速度。

雷达和 IMU 的发布方式：

- 原始雷达点云 `/simulation/scan`：**5 Hz，每条消息 400 个点**，坐标系 `base_link`。每条消息使用同一组在仿真启动时按均匀分布生成的 400 条固定射线方向，避免相邻帧的随机采样方向不同造成 GICP 对应关系抖动。没有返回的射线会在该消息内重新采样，保证每条消息仍有 400 个点。
- 累积雷达点云 `/simulation/scan_accumulated`：仿真节点在内部累积 5 条原始扫描，共 **2000 个点**，以 **1 Hz** 发布，坐标系 `base_link`。累积时会把每个点从它被观测时的机体系变换到发布时刻的机体系。第一部分定位节点使用这个话题。
- 模拟 IMU `/simulation/imu`：**20 Hz**，坐标系 `base_link`。`linear_acceleration` 是机体系比力（包含重力反作用），`angular_velocity` 是机体系角速度；两者都在真值上分别叠加独立的零均值高斯噪声。消息中的 `orientation` 不可用，对应的协方差第一项为 `-1`。

这里有意不模拟点云的运动畸变（point cloud motion compensation）：仿真里的每一帧 `/simulation/scan` 都是在同一个瞬时位姿下生成的，点云消息里也没有逐点时间戳。真实雷达在一帧采集期间机器人会运动，需要结合 IMU/里程计和逐点时间戳把点云去畸变；本作业为了简化代码，直接给出无畸变点云，所以定位节点和里程计节点都不需要实现去畸变。

机器人的固定高度是 `z = 0.3 m`。初始位姿为 `(0, 0, 0)`，位于 R 图形下方走廊中的一个空闲栅格内。

### 发布的话题

| 话题 | 类型 | 坐标系 | 含义 |
| --- | --- | --- | --- |
| `/map` | `nav_msgs/msg/OccupancyGrid` | `map` | 完整的二维障碍地图。 |
| `/map_cloud` | `sensor_msgs/msg/PointCloud2` | `map` | 3D 地图点云。 |
| `/simulation/scan` | `sensor_msgs/msg/PointCloud2` | `base_link` | 5 Hz、每帧 400 点的原始雷达点云。 |
| `/simulation/scan_accumulated` | `sensor_msgs/msg/PointCloud2` | `base_link` | 1 Hz、每帧 2000 点的累积点云，供第一部分定位使用。 |
| `/simulation/imu` | `sensor_msgs/msg/Imu` | `base_link` | 20 Hz 模拟 IMU。 |
| `/simulation/true_pose` | `visualization_msgs/msg/Marker` | `map` | 真实位姿箭头。 |

## 依赖

已在 ROS 2 Jazzy、PCL 1.14、Eigen 3.4、Boost 和 `small_gicp` 1.0.0 下测试。

```bash
sudo apt install \
  ros-jazzy-pcl-conversions ros-jazzy-tf2-ros ros-jazzy-rviz2 \
  ros-jazzy-nav-msgs ros-jazzy-visualization-msgs \
  libpcl-dev libeigen3-dev libboost-dev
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

IKFoM 已经放在 `include/IKFoM/` 中，不需要额外安装。

## 构建与运行

把整个 `hw6` 目录放进 colcon 工作空间：

```bash
mkdir -p ~/ros2_ws/src
ln -s /absolute/path/to/RM2027-ALGO-Tutorial/Homework/hw6 ~/ros2_ws/src/hw6_localization

cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select hw6_localization --symlink-install
source install/setup.bash
```

运行第一部分：

```bash
ros2 launch hw6_localization hw6_localization.launch.py
```

运行第二部分：

```bash
ros2 launch hw6_localization hw6_odometry.launch.py
```

运行组合模式（经典 `map -> odom -> base_link`）：

```bash
ros2 launch hw6_localization hw6_combined.launch.py
# 无界面运行时可以关闭 RViz：
ros2 launch hw6_localization hw6_combined.launch.py rviz:=false
```

在第一、第二个启动文件里，相应节点会直接发布 `map -> base_link`，所以它们不能同时运行。第三个启动文件把两者放在同一棵 TF 树里：

- 定位节点发布 `map -> odom`（低频、基于静态地图的 GICP 修正）；
- 里程计节点发布 `odom -> base_link`（高频、IMU + 局部地图 GICP）；
- 导航/RViz 查询 `map -> base_link` 时会自动得到两者的组合。

组合模式中，定位节点通过 `publish_map_to_odom: true` 切换行为，并通过 TF 查询 `odom -> base_link`，计算：

$$
T_{\text{map},\text{odom}} = T_{\text{map},\text{base}} \cdot T_{\text{odom},\text{base}}^{-1}
$$

其中 $T_{\text{map},\text{base}}$ 是静态地图 GICP 的估计，$T_{\text{odom},\text{base}}$ 来自里程计节点的 TF。组合模式下，定位节点还会用上一时刻的 `map -> odom` 和当前 `odom -> base_link` 预测一个初值，再用它运行 GICP；这样在 `pose_std_yaw` 很大、机器人快速转向时比只用上一帧 1 Hz 位姿更稳。三个启动文件都从 `config/hw6.yaml` 加载参数；组合模式还会覆盖相应的 frame 参数。

不使用 RViz 时，可以用下面的命令检查仿真数据：

```bash
ros2 topic hz /simulation/scan                 # 约 5 Hz
ros2 topic echo --once /simulation/scan --field width   # 400
ros2 topic hz /simulation/scan_accumulated     # 约 1 Hz
ros2 topic echo --once /simulation/scan_accumulated --field width  # 2000
ros2 topic hz /simulation/imu                  # 约 20 Hz
```

## 第一部分：基于 GICP 的定位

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

### 2. 构造函数：初始化 TF 发布器

定位节点默认负责 `map -> base_link`：

```cpp
tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
```

如果使用组合模式（`publish_map_to_odom: true`），定位节点改为发布 `map -> odom`。它需要同时创建 `tf2_ros::Buffer` 和 `tf2_ros::TransformListener`，在回调中查询 `odom -> base_link`，按 `T_map_odom = T_map_base * T_odom_base^{-1}` 计算修正并发布。相关 TODO 注释已经在 `localization_node.cpp` 中给出。

### 3. 回调函数：GICP 和 TF

对每个累积扫描（`/simulation/scan_accumulated`，1 Hz、2000 点）：

1. 用 `pcl::fromROSMsg` 把消息转成 PCL 点云。
2. 转成 `small_gicp::PointCloud`，用 `small_gicp::voxelgrid_sampling` 降采样，再估计协方差。
3. 用上一帧的位姿作为初始猜测运行 GICP：

   ```cpp
   auto result = registration_.align(
       *target_cloud_, *source_cloud_, *target_tree_, current_pose_);
   ```

4. `result.T_target_source` 就是估计出的 `map -> base_link` 变换。`result.converged` 为真时更新 `current_pose_`。
5. 把 `current_pose_` 转成 `geometry_msgs/msg/TransformStamped`，设置 `frame_id = map`、`child_frame_id = base_link`，通过 `tf_broadcaster_->sendTransform(...)` 发布。

不要每次回调都把 `current_pose_` 重置为单位矩阵；上一次的估计是下一次扫描的初始值。

### 预期结果与测试

- 启动后 RViz 中能看到二维地图、3D 地图点云和绿色真实位姿箭头。
- 定位节点会打印 GICP 的收敛状态、内点数量和估计位姿。
- 橙色累积扫描应贴合地图的地面和墙面。
- `base_link` 的 TF 坐标轴应跟随绿色真实位姿箭头。
- 可以在另一个终端中查看 TF：

  ```bash
  source ~/ros2_ws/install/setup.bash
  ros2 run tf2_ros tf2_echo map base_link
  ```

  启动命令后需要等待下一次 1 Hz 累积扫描。默认参数下，位置误差通常约为几厘米，偏航误差小于 0.05 rad。

## 第二部分：IMU + 点云里程计

打开 `src/odometry_node.cpp`。节点结构、参数、状态流形、过程模型和导数已经给出，你需要实现订阅/发布、IMU 预积分、IKFoM 更新和 GICP 测量更新。

### 状态和模型

状态按以下顺序排列：

$$
x = (p, R, v, \omega, a)
$$

- `p`：世界坐标系下的位置
- `R`：从机体系到世界坐标系的旋转
- `v`：世界坐标系下的线速度
- `omega`：机体系角速度
- `a`：机体系线加速度（比力）
- 不估计 IMU 偏置

连续时间状态方程：

$$
\begin{aligned}
\dot p &= v \\
\dot R &= R[\omega]_\times \\
\dot v &= R a + g \\
\dot \omega &= 0 \\
\dot a &= 0
\end{aligned}
$$

其中 $g = (0, 0, -9.81)^T$。IMU 被当作状态的观测，而不是过程输入，这一点和 Point-LIO 的 output state 模型一致。

对应的 IKFoM 过程和观测函数已经写在 `include/hw6_localization/odometry_model.hpp` 中，包括：

- `processModel`：上述状态方程
- `processJacobian`：过程模型对状态的雅可比
- `processNoiseJacobian`：过程噪声映射
- `imuMeasurement`、`imuMeasurementJacobian`：IMU 输出观测
- `poseMeasurement`、`poseMeasurementJacobian`：GICP 位姿观测

这些函数已经处理好了旋转流形、右扰动和雅可比。你不需要自己推导微分几何或李群公式。

### IMU 预积分

`include/hw6_localization/imu_preintegration.hpp` 提供了一个不含偏置的预积分器：

$$
\begin{aligned}
\Delta p_{k+1} &= \Delta p_k + \Delta v_k dt + \frac{1}{2}\Delta R_k a_k dt^2 \\
\Delta v_{k+1} &= \Delta v_k + \Delta R_k a_k dt \\
\Delta q_{k+1} &= \Delta q_k \otimes \mathrm{Exp}(\omega_k dt)
\end{aligned}
$$

IMU 回调用它维护一个从上一帧雷达开始的 delta。点云回调读取这个 delta，用最近一次雷达状态和速度预测当前帧相对上一帧的位姿，作为 GICP 的初始猜测。这个 delta 由 `std::mutex` 保护，因为 IMU 回调和点云回调可能同时运行。

### 你需要实现的内容

1. **发布和订阅**
   - 创建 IMU 和点云订阅。
   - 建议把两个订阅放在不同的互斥回调组里，并让 `main` 中的 `MultiThreadedExecutor` 使用两个线程；IMU 队列要深，点云队列可以浅一些。
   - 创建 `nav_msgs/msg/Odometry` 发布器和 `tf2_ros::TransformBroadcaster`。

2. **IMU 回调**
   - 用时间戳计算 `dt`。
   - 在 mutex 下把 IMU 积分进 `ImuPreintegrator`。
   - 用 `filter_->predict(dt, Q_, Input{})` 预测状态。
   - 用 IKFoM 的 `update_iterated_dyn_runtime_share` 对 IMU 输出做观测更新：

     ```cpp
     z_imu = [gyro; acc]
     h_imu(x) = [omega; a]
     ```

     `H_imu` 在 `omega` 和 `a` 对应位置上是单位阵，`R = R_imu_`。具体写法见源文件 TODO 注释。

3. **点云回调**
   - 把当前点云转换为 `small_gicp` 点云。
   - 维护最近 `local_map_frames_` 帧历史点云（默认 20 帧）。每一帧保存采集时的 ESKF 位姿；每次用这些位姿把历史点云从各自机体系变换到 `map` 坐标系，拼成一个滑动窗口局部地图。当前点云作为 source，和这个局部地图做 GICP。它不是完整在线地图，只保留最近若干帧。
   - 用预积分 delta 和 `last_lidar_pose_` 预测当前帧的全局位姿，作为 GICP 初始猜测。
   - 因为 target 已经在 `map` 坐标系，`result.T_target_source` 直接就是当前帧的全局位姿观测：

     ```cpp
     z_lidar = [p_meas; 0, 0, 0]
     h_lidar(x) = [p_state; log(R_meas^T R_state)]
     ```

     `H_lidar` 在位置和旋转对应位置上是单位阵，`R = R_lidar_`。残差的旋转部分就是 `log(R_state^T R_meas)`。
   - 更新滤波器，更新 `last_lidar_pose_` 和 `last_lidar_velocity_`，清空预积分 delta，把当前点云和当前 ESKF 位姿加入窗口，超过 `local_map_frames_` 时弹出最旧的一帧。
   - 发布 `map -> base_link` TF 和 `nav_msgs/msg/Odometry`。
   - GICP 不收敛或内点数太少的帧要跳过更新，但当前帧仍应保留在窗口里。
- 可以尝试把 `local_map_frames` 设为 10 或 20，比较局部地图大小对漂移的影响。

LIO 系统通常会维护一个局部地图来给当前点云提供匹配目标。为了能在线插入、删除和高效最近邻查询，常见实现会使用动态空间索引，例如 FAST-LIO2 的 **ikd-Tree**（增量 k-d 树）和 Faster-LIO 的 **iVox**（增量体素地图）。本作业为了简单，不实现这些动态数据结构，也不建立完整的在线地图；只保留最近 `local_map_frames` 帧点云，每次匹配时按 ESKF 位姿把它们拼成 `map` 坐标系的局部地图，并临时建立 KdTree。窗口帧数可以在 `config/hw6.yaml` 中修改，默认是 20 帧。

需要特别注意：局部地图中的每一帧是用“采集时的 ESKF 位姿”放到 `map` 坐标系里的。如果 ESKF 的位置估计已经有累积误差，局部地图也会带着同样的偏移；GICP 匹配到的是这张已经偏移的局部地图，因此它能保持局部一致性，但不能提供绝对位置修正。第二部分是里程计而不是静态地图定位，所以长时间运行、没有回环检测或因子图平滑时出现位置漂移是正常的；要得到绝对定位，需要像第一部分那样匹配静态先验地图，或引入回环/关键帧优化。窗口也不是越大越好：窗口内的历史帧都保留着当时的 ESKF 位姿，帧数越多可能把更多已经漂移的旧帧带进局部地图。

### 预期结果与测试

- `ros2 launch hw6_localization hw6_odometry.launch.py` 后，RViz 中应能看到地图、地图点云、5 Hz 原始扫描、真实位姿箭头和蓝色里程计坐标轴。
- 里程计节点会以 1 Hz 打印估计位姿；仿真节点也会以 1 Hz 打印真实位姿。
- 用下面的命令查看输出：

  ```bash
  ros2 topic echo --once /odometry --field pose.pose
  ros2 run tf2_ros tf2_echo map base_link
  ```

- 完成 odometry-only 的测试后，请再运行组合模式：

  ```bash
  ros2 launch hw6_localization hw6_combined.launch.py
  ```

  在 RViz 或 TF 中检查 `map -> odom -> base_link` 这棵树，并对比组合模式与 odometry-only 模式下 `map -> base_link` 总位姿的漂移行为。组合模式让定位节点在低频用静态地图修正 `map -> odom`，因此长时间绝对位置漂移应明显减小；请记录两种模式的轨迹差异，并解释为什么只运行里程计节点时即使局部相对运动还可以，绝对位姿仍会漂移。

- 默认参数不一定是最优的。请重点完成下面的 Q/R 实验，并观察估计轨迹如何变化。

## 必做实验：修改 Q 和 R

在 `config/hw6.yaml` 的 `odometry_node` 部分修改参数，然后重新运行第二部分。三个参数都是 6 × 6 协方差矩阵：

- `q`：过程噪声，顺序为 `[角速度 xyz, 线加速度 xyz]`
- `r_lidar`：GICP 位姿观测噪声，顺序为 `[位置 xyz, 旋转 xyz]`
- `r_imu`：IMU 观测噪声，顺序为 `[角速度 xyz, 线加速度 xyz]`

默认配置用 6 个值表示 6 × 6 对角矩阵；也可以写 36 个值表示完整的行优先矩阵。矩阵必须对称正定。

请至少完成以下实验，并记录你观察到的现象：

1. **修改 `q`**：例如把加速度部分的三个值从 `100.0` 改成 `1.0` 或 `1000.0`，观察里程计的响应速度、平滑程度和漂移。
2. **修改 `r_lidar`**：例如把所有元素乘以 10 或 100，观察 GICP 位姿更新变强或变弱时，估计轨迹怎样变化。
3. **修改 `r_imu`**：例如把所有元素乘以 10 或 100，观察 IMU 更新变弱后，状态估计的平滑程度、滞后和漂移。

一般来说，更大的 `q` 会让滤波器更愿意让状态快速变化；更大的 `r` 会让滤波器更相信预测、减少对相应测量的依赖。请结合自己实际观察到的结果讨论，不要只背结论。

## 排查问题

- **RViz 中没有 TF**：检查节点是否发布 `map -> base_link`，以及启动的是第一部分还是第二部分的节点。两个节点不要同时启动。
- **第一部分定位不准**：确认 `localization_node` 订阅的是 `/simulation/scan_accumulated`，并且 target 地图点云已经完成了降采样和协方差估计。
- **第二部分初始化时位姿跳变**：确认第一次点云只保存进局部地图窗口，不做 GICP；同时确认 IMU 消息时间戳的 `dt` 没有异常大。
- **IMU 更新后位置明显滞后**：先检查 `q` 和 `r_imu`，再检查 IMU 队列深度以及回调组是否让 IMU 回调被点云 GICP 阻塞。
- **构建找不到 small_gicp**：用 `sudo make install` 安装在找到它的前缀（默认 `/usr/local`），执行 `sudo ldconfig`，然后重新构建。
- **RViz 中某些点云或 TF 显示不出来**：检查对应节点是否已经发布对应话题，以及 RViz 的 Fixed Frame 是否为 `map`。
