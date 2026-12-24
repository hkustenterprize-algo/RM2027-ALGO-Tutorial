# 小作业 3：哨兵自瞄坐标变换与目标定位（URDF + TF2 + Eigen）

## 目标

哨兵底盘和云台一直在运动，固定在枪管旁的相机看到的敌方装甲板坐标 $p_{\text{cam}}$ 也会随之剧烈跳动。本作业通过 **URDF + TF2 + Eigen**，将相机系观测点还原到静止的世界坐标系 `world`：

$$
p_{\text{world}} = T_{\text{world, base}} \cdot T_{\text{base, main}} \cdot T_{\text{main, yaw}} \cdot T_{\text{yaw, pitch}} \cdot T_{\text{pitch, cam}} \cdot p_{\text{cam}}
$$

本目录已建好包框架 [src/sentry_tf_pkg/](src/sentry_tf_pkg/)（含 `package.xml`、`CMakeLists.txt`、`rviz/sentry_tf.rviz`、默认 `config/params.yaml` 以及模拟视觉节点 `fake_vision_detector.cpp`），你可以直接 `colcon build --symlink-install` 验证环境，再往里面补全以下 4 项内容。

```text
sentry_motion_node (你写)     ──► /tf (world->base_link) + /joint_states
robot_state_publisher (内置)  ──► 结合 URDF 发布 base_link -> ... -> camera_link
fake_vision_detector (已提供) ──► 发布 /armor/in_camera + 真值绿球 /armor/gt_marker
armor_localizer (你写)        ──► 还原 /armor/in_world + 估计红球 /armor/marker + 正运动学校验
```

---

## 任务要求

两个自写节点均采用 OOP 类（继承 `rclcpp::Node`，`.hpp` 放 `include/sentry_tf_pkg/`，`.cpp` 放 `src/`，命名空间 `RM2027`），写完后在 `CMakeLists.txt` 取消对应两行注释即可编译安装。

### 1. 扩展 URDF（`urdf/sentry_camera.urdf`）

在文件末尾 `TODO` 处新增 `camera_link`（加一个小型 `<visual>` 方块方便观察）及 `fixed` 关节 `camera_joint`：
- `parent="small_pitch_link"`，`child="camera_link"`
- `<origin xyz="0.12 0.0 0.05" rpy="0 0 0" />`

### 2. 哨兵运动节点 `sentry_motion_node`

节点名 `sentry_motion_node`，用 20 Hz（`50 ms`）定时器按运行时间 $t$（秒）同时输出：
1. **广播底盘 TF**（`world -> base_link`）：
   - 平移：$(0.8\cos(0.3t),\; 0.8\sin(0.3t),\; 0.2)$
   - 旋转：绕 Z 轴 $\psi = 0.2t$（用 `Eigen::AngleAxisd` / `Eigen::Quaterniond` 构造，通过 `tf2::toMsg` 写入，避免四元数顺序错误）
2. **发布 `/joint_states`**（`sensor_msgs::msg::JointState`，队列 `10`）：
   - `name`：`{"main_gimbal_joint", "small_yaw_joint", "small_pitch_joint"}`
   - `position`：`{0.5 * t, 0.35 * std::sin(1.5 * t), 0.25 * std::sin(2.0 * t)}`

### 3. 装甲板定位与校验节点 `armor_localizer`

节点名 `armor_localizer`，内部维护 `tf2_ros::Buffer` 与 `tf2_ros::TransformListener`：

1. **世界系定位**：订阅 `/armor/in_camera`（`PointStamped`），查 `lookupTransform("world", msg->header.frame_id, tf2::TimePointZero)`（用 `try-catch` 处理异常），经 `tf2::transformToEigen` 转为 `Eigen::Isometry3d` 后计算 $p_{\text{world}} = T_{\text{world, cam}} \cdot p_{\text{cam}}$：
   - 发布 `/armor/in_world`（`PointStamped`，`frame_id = "world"`）
   - 发布 `/armor/marker`（`visualization_msgs::msg::Marker`，红色不透明球体，直径 `0.18 m`）
   - 每秒节流打印一次 `p_cam -> p_world`
2. **Eigen 手动正运动学校验（1 Hz）**：订阅 `/joint_states` 缓存关节角（建议保留上一帧时间戳 `sample.stamp` 避免与 `robot_state_publisher` 的单帧时序差），按 URDF 的 `origin` 与 `axis` 手动连乘 $T_{\text{base, main}} \cdot T_{\text{main, yaw}} \cdot T_{\text{yaw, pitch}} \cdot T_{\text{pitch, cam}}$，与 `lookupTransform("base_link", "camera_link", sample.stamp)` 对比，打印位置误差和旋转角误差（均 `< 1e-3` 判为 `PASS`）。

### 4. 一键启动（`launch/sentry_tf.launch.py`）

同时启动 `robot_state_publisher`（读取 `sentry_camera.urdf`）、`sentry_motion_node`、`fake_vision_detector`（加载 `params.yaml`）、`armor_localizer`（加载 `params.yaml`）以及 `rviz2`（加载 `rviz/sentry_tf.rviz`，支持 `rviz:=false` 关闭）。

---

## 构建与验收

在 `Homework/hw3/` 下构建并运行：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch sentry_tf_pkg sentry_tf.launch.py
```

验收项：
- [ ] RViz2 中哨兵持续巡逻摆头，红色估计球（`/armor/marker`）稳稳停在 `(3.0, 1.0, 0.5)` 并与半透明绿球（`/armor/gt_marker`）重合。
- [ ] `armor_localizer` 每秒输出 `[FK Check]`，位置与旋转误差均 `< 1e-3`（`PASS`）。
- [ ] `ros2 run tf2_tools view_frames` 显示完整 6 级 TF 树：`world -> base_link -> main_gimbal_link -> small_yaw_link -> small_pitch_link -> camera_link`。
- [ ] 修改 `config/params.yaml` 中的 `target_world_xyz` 后重启，`/armor/in_world` 和红球同步变化。

> **提示**：如果红球跟着云台乱飞，检查 `lookupTransform` 是否两个坐标系写反；如果编译完找不到节点，检查 `CMakeLists.txt` 是否取消注释。

---

## Bonus（选做）

**云台逆向追踪**：新增 `gimbal_tracker` 和 `launch/tracking.launch.py`，将 `fake_vision_detector` 的 `moving_target` 设为 `true`；在 `gimbal_tracker` 中订阅 `/armor/in_world`，用 `T_world_base.inverse()` 把移动目标变回 `base_link`，反解 `main_gimbal_joint` 与 `small_pitch_joint`（注意限幅与绕 `+Y` 抬头为负）驱动云台在 RViz2 中自动追球。

---

## 提交

提交 `src/sentry_tf_pkg/` 下的源码、配置和构建文件，**不要**提交 `build/`、`install/`、`log/`。
