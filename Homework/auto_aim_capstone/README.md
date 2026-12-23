# 自瞄综合大作业：RM2027 端到端闭环自瞄系统

## 1. 作业目标与课程衔接

在前面的课程与小作业中，你已经分别掌握了自瞄链路的各个核心积木：

- **Lecture 3 / HW3**：URDF / TF2 与 Eigen `SE(3)` 刚体坐标变换；
- **Lecture 4.1–4.2**：OpenCV 图像处理、灯条提取与装甲板配对；
- **Lecture 4.4 / HW4**：相机标定、`solvePnP` 3D 位姿解算与重投影校验；
- **Lecture 5 / HW5**：13 维整车运动学建模与扩展卡尔曼滤波（EKF）小陀螺追踪。

本大作业将上述模块**完整串联为一个端到端闭环自瞄系统**，并补齐上车实战的最后一块核心拼图——**重力 + 空气阻力弹道解算、系统延迟与飞行时间提前量预测、最优装甲板选择与火控开火决策**。

---

## 2. 仿真器选型说明

本大作业内置一套基于 **C++17 + OpenCV 4 + Eigen 3** 的轻量级闭环自瞄仿真器（无需安装 MuJoCo / OpenGL GPU 驱动或完整 ROS 2 仿真工作空间，在 Ubuntu 24.04 ARM64/x86 虚拟机及无头 SSH 环境下均可零报错一键编译运行），并完整模拟以下真实物理与系统特性：

1. **合成工业相机渲染**：按真实透视投影、背向剔除与 15° 装甲板倾角渲染敌方 4 块装甲板、发光灯条、传感器噪声、背景异色干扰物及柱体遮挡；
2. **云台动力学与系统延迟**：模拟 55 ms 视觉-通信-电控链路延迟、云台比例跟踪与角速度限幅；
3. **1000 Hz 弹丸 RK4 物理积分**：精确模拟 17 mm 弹丸初速抖动、重力（$g = 9.81\ \text{m/s}^2$）与二次空气阻力（$\mathbf{a}_d = -k\|\mathbf{v}\|\mathbf{v}$）；
4. **精确 3D 装甲板击打判定**：在运动/旋转装甲板局部系下做线段-受击矩形求交，自动统计命中率、EKF 误差并生成评测报告与诊断图。

---

## 3. 系统架构与目录结构

```text
[ClosedLoopSimulator (60 Hz 相机帧 + 1000 Hz 物理/弹丸)]
        │  image_bgr + GimbalState(yaw, pitch)
        ▼
┌───────────────────── AutoAimPipeline (你需要补全) ──────────────────────┐
│ Task 01: detectArmors()          BGR 图像 -> 4 个有序像素角点           │
│ Task 02: solveArmorPnP()         像素角点 -> 相机光学系 3D 位姿 (R, t)  │
│ Task 03: transformToWorld()      相机系 -> 云台系 -> 世界系 [ax,ay,az,ψ]│
│ Task 04: updateWholeVehicleEKF() 13 维整车 EKF 追踪与遮挡滑行           │
│ Task 05: computeAimCommand()     重力+风阻弹道 -> 提前量预测 -> 选板火控│
└─────────────────────────────────────────────────────────────────────────┘
        │  AimCommand(target_yaw, target_pitch, fire)  ──(55 ms 延迟)──►
        ▼
[云台动力学 & 10 Hz 发射机构 & 3D 装甲板碰撞评测]
```

目录结构如下：

```text
Homework/auto_aim_capstone/
├── README.md                                  # 本说明文档
├── CMakeLists.txt                             # CMake 构建配置
├── run.sh                                     # 一键编译、全场景评测与可视化脚本
├── config/
│   └── sim_config.yaml                        # 相机内参、外参、装甲板几何与弹道物理参数
├── include/auto_aim_capstone/
│   ├── types.hpp                              # 公共结构体与坐标系旋转工具函数
│   ├── simple_ekf.hpp                         # 通用 13 维 EKF 模板（复用自 Lecture 5 / HW5）
│   ├── simulator.hpp                          # 闭环仿真器接口
│   └── auto_aim_pipeline.hpp                  # 自瞄流水线接口定义
├── src/
│   ├── simulator.cpp                          # 闭环仿真器实现（只读，可供调试参考）
│   ├── main.cpp                               # 评测入口与指标统计
│   └── auto_aim_pipeline.cpp                  # 【你的主要编码文件】Task 01 ~ Task 05
└── scripts/
    └── evaluate.py                            # 评测可视化脚本（生成 output/eval_summary.png）
```

---

## 4. 坐标系与数学约定（务必仔细阅读）

1. **世界坐标系 `world`（右手 FLU）**：$+X$ 向前，$+Y$ 向左，$+Z$ 向上。己方云台转轴中心位于 $(0,\ 0,\ z_{\text{pivot}})$（默认 $z_{\text{pivot}} = 0.45\ \text{m}$）。
2. **云台姿态角 `(yaw, pitch)`**：
   - `yaw`：绕 $+Z_{\text{world}}$ 逆时针为正；
   - `pitch`：**仰角向上为正**（抬头为正、低头为负），因此枪管方向单位向量为 $[\cos p \cos y,\ \cos p \sin y,\ \sin p]^T$，旋转矩阵为：
     $$R_{\text{world, gimbal}} = R_z(\text{yaw}) \cdot R_y(-\text{pitch})$$
     （可直接使用 `types.hpp` 中的 `gimbalToWorldRotation(yaw, pitch)`）。
3. **相机光学系 `camera_optical`（OpenCV 标准）**：$+X$ 向右，$+Y$ 向下，$+Z$ 向前（光轴）。固定外参旋转为 `cameraToGimbalRotation()`，平移为 `cfg_.cam_in_gimbal`。
4. **装甲板局部系与 3D 角点顺序**（与 `solvePnP` 一致）：
   - `0`（左上）：$(-W/2,\ -H/2,\ 0)$；`1`（右上）：$(+W/2,\ -H/2,\ 0)$；
   - `2`（右下）：$(+W/2,\ +H/2,\ 0)$；`3`（左下）：$(-W/2,\ +H/2,\ 0)$。
   - 局部系 $+Z_A$ 指向车体内部，因此世界系下的装甲板朝向角为：
     $$\text{armor\_yaw} = \text{atan2}\big((R_{\text{world, armor}} \mathbf{e}_z)_y,\ (R_{\text{world, armor}} \mathbf{e}_z)_x\big)$$
5. **13 维整车状态向量**（与 HW5 完全一致）：
   $$\mathbf{x} = [c_x,\ c_y,\ c_z,\ v_x,\ v_y,\ v_z,\ \text{yaw},\ v_{\text{yaw}},\ r_1,\ r_2,\ h_1,\ h_2,\ h_3]^T$$
   第 $i \in \{0,1,2,3\}$ 块装甲板位置为 $a_x = c_x - r_i \cos\psi_i,\ a_y = c_y - r_i \sin\psi_i,\ a_z = c_z + h_i$（其中 $h_0 = 0$）。

---

## 5. 任务拆解（补全 `src/auto_aim_pipeline.cpp`）

### `Task 01`：`detectArmors()` — 传统视觉装甲板检测
- 从 BGR 图像中提取高亮且符合敌方颜色（`cfg_.enemy_color`）的候选灯条，过滤背景白光反光与异色干扰物；
- 按长度比、中心高度差、倾角差与装甲板宽高比进行两两配对，输出 4 个有序像素角点（左上 → 右上 → 右下 → 左下）。

### `Task 02`：`solveArmorPnP()` — 3D 位姿解算与平面双解消歧
- 构造 4 个 3D 物体点，调用 `cv::solvePnPGeneric(..., cv::SOLVEPNP_IPPE)` 获取平面 PnP 的两个候选解（注意：装甲板为矩形而非正方形，勿使用 `SOLVEPNP_IPPE_SQUARE`）；
- **消除平面 PnP 双解歧义（实战关键点）**：由于远距离小矩形存在镜像双解，利用 RM 装甲板固定 15° 内倾先验（相机光学系 $+Y$ 向下，正确解满足 $R_{\text{cam,armor}}(1,2) \approx -\sin 15^\circ$）挑选物理一致的解；
- 用 `cv::Rodrigues` 转旋转矩阵，并结合深度范围检查与 `cv::projectPoints` 重投影误差剔除异常解。

### `Task 03`：`transformToWorld()` — `SE(3)` 坐标变换
- 按 `camera_optical -> gimbal_pitch -> world` 变换链求得装甲板世界系 3D 位置与 `armor_yaw`。

### `Task 04`：`updateWholeVehicleEKF()` — 13 维整车 EKF 追踪与遮挡滑行
- 完成首帧初始化、单次 `ekf_.predict(dt)`、最小代价值（角度差 + 位置误差）ID 匹配与跨 $\pm\pi$ 角度解缠；
- 支持单/双板噪声切换、半径与高度差限幅、发散熔断保护；
- **遮挡鲁棒性**：短时间丢帧（如 `< 0.6s`）保持 `predict()` 惯性滑行预测，超时则失锁等待重初始化。

### `Task 05`：`solveBallisticPitch()` & `computeAimCommand()` — 弹道、提前量与火控
- **重力 + 空气阻力弹道解算**：给定相对枪口的水平距离与高度差，迭代求解使弹丸精确命中目标高度所需的枪管仰角 `pitch` 与飞行时间 `tof`（推荐使用 2D RK4 打靶迭代或空气阻力解析迭代）；
- **延迟与飞行时间耦合迭代**：计算总提前量 $t_{\text{lead}} = t_{\text{latency}} + t_{\text{fly}}$，迭代预测 $t + t_{\text{lead}}$ 时刻的 4 块装甲板位置；
- **最优装甲板选择**：优先选择最正对己方的装甲板（可加入适当迟滞防止 45° 切换抖动）；
- **火控开火门控**：仅在 EKF 已收敛、云台跟踪误差进入装甲板受击包络、且目标装甲板朝向角合理时置 `cmd.fire = true`。

---

## 6. 编译、运行与分模块调试

```bash
cd ~/tuto/Homework/auto_aim_capstone

# 一键编译 + 运行全部 4 个场景 + 生成评测图 output/eval_summary.png
chmod +x run.sh
./run.sh

# 仅运行单个场景（1=patrol, 2=spin_slow, 3=spin_fast_move, 4=composite）
./build/auto_aim_sim --scenario 2 --headless

# 带实时 OpenCV HUD 窗口运行（需本地桌面或 X11 转发）
./build/auto_aim_sim --scenario 3 --gui

# 【强烈推荐的分段调试模式】跳过 Task 01~03，直接用带噪世界系观测测试 Task 04~05
./build/auto_aim_sim --scenario all --mode tracker_only --headless
```

---

## 7. 验收指标与评分参考

评测程序会自动运行以下 4 个难度递进场景（各占 25% 权重，总分 100 分）：

| 场景 | 名称 | 运动特征 | 命中率达标线 | 最少命中数 | EKF 位置 RMSE | EKF $v_{\text{yaw}}$ RMSE |
|---:|---|---|---:|---:|---:|---:|
| 1 | `patrol` | 平滑往返平移巡逻 | ≥ 75% | ≥ 20 | ≤ 0.15 m | ≤ 0.60 rad/s |
| 2 | `spin_slow` | 中速小陀螺（3.5 rad/s）+ 缓移 | ≥ 60% | ≥ 15 | ≤ 0.18 m | ≤ 0.80 rad/s |
| 3 | `spin_fast_move` | 高速小陀螺（-6.5 rad/s）+ 2D 机动 + 干扰物 | ≥ 50% | ≥ 12 | ≤ 0.20 m | ≤ 1.20 rad/s |
| 4 | `composite` | 远距 + 变速反转 + 柱体遮挡丢帧 | ≥ 45% | ≥ 12 | ≤ 0.22 m | ≤ 1.80 rad/s |

- **基础及格（60 分）**：`--mode full` 完整链路跑通，场景 1、2 全部 `PASS`；
- **良好（80 分）**：4 个场景总分 ≥ 80 且至少 3 个场景 `PASS`；
- **优秀（90+ 分）**：4 个场景全部 `PASS`，总分 ≥ 90，并附 `output/eval_summary.png` 与简要调参分析。

---

## 8. Bonus（选做进阶方向）

1. **高速小陀螺“中心锁敌 + 窗口击发”策略**：当 $|v_{\text{yaw}}| > 5.0\ \text{rad/s}$ 时，云台不再追着单块装甲板左右剧烈摆动，而是瞄准车体旋转中心投影方向，在任意装甲板转入正对窗口的瞬间提前开火，对比“逐板追踪”与“中心锁敌”在场景 3/4 中的命中率与云台能耗差异；
2. **自适应过程噪声 / NIS 门控**：利用 `ekf_.getLastNIS()` 检测目标突然变速反转（如场景 4 第 6 秒），动态放大 `Q` 矩阵以加快角速度跟踪收敛；
3. **ROS 2 节点化封装**：将 `ClosedLoopSimulator` 与 `AutoAimPipeline` 拆分为两个 ROS 2 节点，通过 `/image_raw`、`/gimbal_state`、`/aim_command` 话题通信并用 RViz2 实时可视化。

---

## 9. 提交要求

提交 `src/auto_aim_pipeline.cpp`（若修改了头文件或新增源文件请一并提交）以及全场景评测截图/诊断图 `output/eval_summary.png` 和简短实验报告（说明你的调参思路与各场景指标）。**不要提交 `build/` 目录。**
