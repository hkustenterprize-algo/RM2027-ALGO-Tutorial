# Aim T2 课后作业：视觉标签位姿解算 & 小车跟踪

> **核心目标**：在完整的 ROS 2 虚拟相机与 RViz 2 仿真云台环境中，从图像像素一路打通全链路自瞄——**AprilTag 36h11 检测 + SolvePnP 位姿解算 → TF2 串联坐标变换 → 13 维整车 EKF 小陀螺追踪 → 17mm 含空气阻力弹道解算**。
>
> **零可视化负担**：URDF 串联云台模型、30Hz 虚拟相机 AprilTag 靶车仿真、`/camera/debug_image` 画面叠加、RViz 2 场景配置、发光装甲板、最正对板高亮、车体轨迹拖尾与双弹道对比曲线已 100% 预置在模板中。你只需专心补全 `src/auto_aim_node.cpp` 中的 **Task 01 ~ Task 07**。

---

## 1. 目录结构

```text
aim_hw2/
├── package.xml                  # ROS 2 包清单（仅依赖标准 ROS 2 包 + OpenCV + Eigen3，无自定义 msg）
├── CMakeLists.txt               # 构建 sim_publisher_node 与 auto_aim_node
├── urdf/
│   └── gimbal.urdf              # 串联云台模型：gimbal_odom -> yaw -> pitch -> camera_link -> camera_optical_frame
├── include/
│   └── simple_ekf.hpp           # 通用 EKF 模板（自动数值差分求雅可比，无需手推 H 矩阵）
├── src/
│   ├── sim_publisher_node.cpp   # 30Hz 虚拟相机仿真节点：发布 /joint_states 与 1280x720 AprilTag 靶车图像 /camera/image_raw
│   └── auto_aim_node.cpp        # 【你需要编辑的文件】含 Task 01 ~ Task 07 填空与全部 2D/3D 可视化
├── launch/
│   └── aim_hw2.launch.py        # 一键启动 robot_state_publisher + 仿真 + 自瞄节点 + RViz 2
├── rviz/
│   └── aim_hw2.rviz             # 预置 RViz 2 视角、左侧 /camera/debug_image 面板与 3D MarkerArray 配置
└── README.md
```

---

## 2. 编译与运行

```bash
# 1. 加载 ROS 2 环境并编译
source /opt/ros/jazzy/setup.bash
cd ~/tuto/Homework/aim_hw2
colcon build --symlink-install
source install/setup.bash

# 2. 运行你的作业节点（默认打开 RViz 2）
ros2 launch aim_hw2 aim_hw2.launch.py

# 3. 无头运行（不打开 RViz 2）
ros2 launch aim_hw2 aim_hw2.launch.py rviz:=false
```

---

## 3. 虚拟相机与靶车参数速查

- **虚拟相机内参**（`/camera/image_raw`，`encoding = "bgr8"`，`frame_id = "camera_optical_frame"`）：
  - 分辨率：`1280 × 720`，`30 Hz`
  - 焦距与主点：`fx = fy = 900.0`，`cx = 640.0`，`cy = 360.0`，零畸变
- **AprilTag 靶车参数**：
  - 字典：`cv::aruco::DICT_APRILTAG_36h11`（4 块装甲板分别贴有 ID `0 ~ 3`，黑色外框真实边长 `TAG_SIZE = 0.16 m`）
  - 运动学：匀速巡航 + 小陀螺自旋 `vyaw = 3.5 rad/s`，双半径 `r1 = 0.26 m`, `r2 = 0.20 m`

---

## 4. Task 01 ~ Task 07 清单与阶段视觉反馈

只需编辑 `src/auto_aim_node.cpp`，按顺序完成以下 7 个任务：

| 任务 | 位置 | 核心内容 | RViz 2 即时视觉反馈 |
| --- | --- | --- | --- |
| **Task 01** | `AutoAimNode::detectAndSolvePnP` | 用 `cv::aruco::ArucoDetector(DICT_APRILTAG_36h11)` 检测 AprilTag 4 个 2D 角点，构造 `0.16 m` 3D 物体点，调用 `cv::solvePnP(..., cv::SOLVEPNP_IPPE_SQUARE)` 解出 `rvec, tvec` 并计算重投影误差 | 左侧 `Camera Debug` 面板点亮 **0~3 角点、3D 坐标轴与重投影误差 HUD** |
| **Task 02** | `AutoAimNode::transformTagToOdom` | 用 `tf_buffer_.lookupTransform("gimbal_odom", ...)` 与 `tf2::doTransform` 将 `camera_optical_frame` 下的装甲板位姿变换到 `gimbal_odom`，提取 `[ax, ay, az, armor_yaw]`（`-Z_tag` 方向即指向车体中心的 `armor_yaw`） | 3D 视口点亮 `gimbal_odom` 下的**红色半透明观测装甲板** |
| **Task 03** | `makeMeasurementFunction` | 编写 13 维整车非线性观测函数 `h_id(x)`（推算第 `0~3` 块装甲板的 `[ax, ay, az, armor_yaw]`） | — |
| **Task 04** | `DemoRobotModel::updateFrame` | 遍历 `getArmorList(dt)` 完成最小角度差 ID 匹配与 `±π` 角度解缠（真实装甲板无唯一 ID，需靠几何匹配） | — |
| **Task 05** | `DemoRobotModel::updateFrame` | 按 `best_id` 动态绑定 `h_id`，执行本帧 `ekf_.predict(dt)` 与 `ekf_.update(aligned_obs)`（状态归一化、半径限幅与发散保护已预置） | 点亮**青色发光 4 块重建装甲板 + 车体中心球 + 渐变轨迹拖尾** |
| **Task 06** | `selectMostFacingArmor` & `solveNoDragBallistic` | 选出最正对枪口的装甲板下标 + 无风阻重力抛物线一元二次方程解析解（处理 `delta < 0`，选低伸弹道） | **亮绿色高亮最正对装甲板** + 点亮**浅蓝色无风阻抛物线参考弹道** |
| **Task 07** | `solveDragBallistic` | 17mm 弹丸空气阻力迭代解（`k = (0.47 * 1.169 * pi * 0.0085^2) / (2 * 0.003)`） | 点亮**亮金黄色 17mm 含风阻弹道曲线 + 3D HUD** |

---

## 5. 自动验收标准（`[ALL PASS]`）

运行 `ros2 launch aim_hw2 aim_hw2.launch.py` 后，终端会自动执行三项验收，并在每秒周期日志末尾显示状态标签（全部通过后常驻显示 `| [ALL PASS]`）：

1. **AprilTag + SolvePnP 精度验收（连续检出 30 帧后自动检查）**：
   - 平均重投影误差 `< 2.0 px`。
   - 通过后输出：`[PASS] AprilTag + SolvePnP Verified! Mean Reproj Err=... px (<2.0 px)`
2. **13 维整车 EKF 收敛验收（运行 3.5 秒后自动检查）**：
   - 1 秒预热后车体中心位置 `RMSE < 0.08 m`；
   - 自旋角速度 `|vyaw - 3.5| < 0.35 rad/s`；
   - 非对称双半径 `|r1 - 0.26| < 0.03 m` 且 `|r2 - 0.20| < 0.03 m`。
   - 通过后输出：`[PASS] EKF Convergence Verified! ...`
3. **弹道单元测试（启动时自动运行）**：
   - 校验 `3.0 m` / `5.0 m` / `7.0 m` 三个距离下，无风阻解析解与 17mm 空气阻力迭代解的落点高度残差均 `< 1e-3 m`（且含风阻飞行时间大于无风阻）。
   - 通过后输出：`[PASS] Ballistic Unit Tests (3m / 5m / 7m): No-Drag & 17mm Drag residuals < 1e-3 m!`
