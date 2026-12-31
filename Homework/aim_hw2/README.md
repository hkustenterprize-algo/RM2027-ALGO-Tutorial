# RM2027 自瞄大作业 2（`aim_hw2`）

> **核心目标**：在完整的 ROS 2 仿真云台与 RViz 2 环境中，亲手打通自瞄算法后端核心链路——**TF2 坐标变换 → 13 维整车 EKF 小陀螺追踪 → 17mm 含空气阻力弹道解算**。
>
> **零可视化负担**：URDF 云台模型、RViz 2 场景配置、发光装甲板、最正对板高亮、车体轨迹拖尾与双弹道对比曲线已 100% 预置在模板中。你只需专心补全 `src/auto_aim_node.cpp` 中的 **Task 01 ~ Task 07**，每完成一段即可在 RViz 2 中实时点亮对应特效！

---

## 1. 目录结构

```text
aim_hw2/
├── package.xml                  # ROS 2 包清单（仅依赖标准 ROS 2 包 + Eigen3，无自定义 msg）
├── CMakeLists.txt               # 构建 sim_publisher_node、auto_aim_node（以及参考答案 auto_aim_answer）
├── urdf/
│   └── gimbal.urdf              # 串联云台模型：gimbal_odom -> yaw -> pitch -> camera_link -> camera_optical_frame
├── include/
│   └── simple_ekf.hpp           # 通用 EKF 模板（自动数值差分求雅可比，无需手推 H 矩阵）
├── src/
│   ├── sim_publisher_node.cpp   # 50Hz 仿真节点：发布 /joint_states 与 camera_optical_frame 下的 /detector/armors
│   └── auto_aim_node.cpp        # 【你需要编辑的文件】含 Task 01 ~ Task 07 填空与全部 RViz 2 可视化
├── solution/
│   └── auto_aim_answer.cpp      # 完整参考答案（供核对与对比）
├── launch/
│   └── aim_hw2.launch.py        # 一键启动 robot_state_publisher + 仿真 + 自瞄节点 + RViz 2
├── rviz/
│   └── aim_hw2.rviz             # 预置 RViz 2 视角与 MarkerArray 配置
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

# 3. 无头运行（不打开 RViz 2，适合纯终端验收）
ros2 launch aim_hw2 aim_hw2.launch.py rviz:=false

# 4. 运行参考答案预览完整效果
ros2 launch aim_hw2 aim_hw2.launch.py use_answer:=true
```

---

## 3. Task 01 ~ Task 07 清单与阶段视觉反馈

只需编辑 `src/auto_aim_node.cpp`，按顺序完成以下 7 个任务：

| 任务 | 位置 | 核心内容 | RViz 2 即时视觉反馈 |
| --- | --- | --- | --- |
| **Task 01** | `AutoAimNode::transformArmorsToOdom` | 用 `tf_buffer_.lookupTransform("gimbal_odom", ...)` 与 `tf2::doTransform` 将装甲板从 `camera_optical_frame` 变换到 `gimbal_odom`，提取 `[ax, ay, az, armor_yaw]` | 点亮 `gimbal_odom` 下的**红色半透明观测装甲板** |
| **Task 02** | `makeMeasurementFunction` | 编写 13 维整车非线性观测函数 `h_id(x)`（推算第 `0~3` 块装甲板的 `[ax, ay, az, armor_yaw]`） | — |
| **Task 03** | `DemoRobotModel::updateFrame` | 遍历 `getArmorList(...)` 完成最小角度差 ID 匹配与 `±π` 角度解缠 | — |
| **Task 04** | `DemoRobotModel::updateFrame` | 动态绑定 `h_id`、按单/双板切换 `Q/R`、保证同帧仅 `predict(dt)` 一次并执行 `update` | — |
| **Task 05** | `DemoRobotModel::updateFrame` | `yaw` 归一化、半径 `r1/r2` 限幅 `[0.18, 0.45]` 与速度发散熔断重置 | 点亮**青色发光 4 块重建装甲板 + 车体中心球 + 渐变轨迹拖尾** |
| **Task 06** | `selectMostFacingArmor` & `solveNoDragBallistic` | 选出最正对枪口的装甲板下标 + 无风阻重力抛物线一元二次方程解析解（处理 `delta < 0`，选低伸弹道） | **亮绿色高亮最正对装甲板** + 点亮**浅蓝色无风阻抛物线参考弹道** |
| **Task 07** | `solveDragBallistic` | 17mm 弹丸空气阻力迭代解（`k = (0.47 * 1.169 * pi * 0.0085^2) / (2 * 0.003)`） | 点亮**亮金黄色 17mm 含风阻弹道曲线 + 3D HUD** |

---

## 4. 自动验收标准（`[PASS]`）

运行 `ros2 launch aim_hw2 aim_hw2.launch.py` 后，终端会自动执行两项验收：

1. **弹道单元测试（启动时自动运行）**：
   - 校验 `3.0 m` / `5.0 m` / `7.0 m` 三个距离下，无风阻解析解与 17mm 空气阻力迭代解的落点高度残差均 `< 1e-3 m`（且含风阻飞行时间大于无风阻）。
   - 通过后输出：`[PASS] Ballistic Unit Tests (3m / 5m / 7m): No-Drag & 17mm Drag residuals < 1e-3 m!`
2. **13 维整车 EKF 收敛验收（运行 3.5 秒后自动检查）**：
   - 1 秒预热后车体中心位置 `RMSE < 0.08 m`；
   - 自旋角速度 `|vyaw - 4.0| < 0.35 rad/s`；
   - 非对称双半径 `|r1 - 0.26| < 0.03 m` 且 `|r2 - 0.20| < 0.03 m`。
   - 通过后输出：`[PASS] EKF Convergence Verified! ...`
