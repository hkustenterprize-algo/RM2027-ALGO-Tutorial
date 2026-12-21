# 小作业 6：手写 ICP 与卡尔曼滤波观测摆

本目录对应 Nav Tutorial 1（第 6 章）的两个课后练习。两个练习都是 C++ 骨架，按代码中的 `TODO` 补全即可。

- `icp_student.cpp`：手写 ICP 配准。匹配与优化部分只允许使用 Eigen 和 Ceres。
- `pendulum_kf_student.cpp`：用卡尔曼滤波观测单摆。

在完成 TODO 之前，两个程序也可以编译运行：`icp_matching()` 目前返回单位变换，`kalmanUpdate()` 目前原样返回旧状态。

---

## 1. 手写 ICP：`icp_student.cpp`

### 已提供

- `generate_shape(rotation, translation)`：生成固定基础形状后再旋转和平移。
  - 1000 个单位边长四面体表面点；
  - 300 个半径为 1/5 的球面点，球心位于四面体一条棱的 3/4 处；
  - 每次调用使用相同随机种子，因此 `source` 和 `target` 是同一个点云经过不同位姿变换的结果。
- `TRANSFORMS_LIST`：几组小旋转、小平移的真值变换。
- `solve_rigid_alignment()`：Ceres 求解脚手架，已经建好 `Problem`、残差块和求解器。
- 主函数：对每组变换打印真值变换、ICP 结果、旋转测地距离误差和平移误差，并输出 `icp_results.csv`。

### 需要补全

1. `RigidAlignmentCost::operator()`：把旋转后的点加上平移，再减去目标点，填入三个残差。`ceres::AngleAxisRotatePoint()` 已经调用好，不需要了解其他 Ceres API。
2. `icp_matching()`：按代码注释补全 ICP 主循环。建议做暴力最近邻搜索，迭代“变换 source → 找最近邻 → 调用 `solve_rigid_alignment()` → 更新变换”，直到旋转和平移变化足够小。

匹配和优化部分只使用 Eigen 与 Ceres，不要调用 PCL 等点云库。

完成后，每组变换的旋转误差和平移误差应接近 0。

### 运行与可视化

```bash
make
./icp_student
python3 plot_icp.py
```

`plot_icp.py` 会读取 `icp_results.csv`，以交互式 3D 图显示每组变换的 target 和 ICP 对齐结果。若当前没有图形显示环境，则保存为 `icp_result.png`。

---

## 2. 卡尔曼滤波观测摆：`pendulum_kf_student.cpp`

### 已提供

- 常量：摆球质量 `0.3`、重力加速度 `9.8`、摆长 `1.0`、控制力矩 `0`、时间步长 `0.04`；
- 状态 `x = [角度, 角速度]`，以及 `KalmanState { state, covariance }`；
- 非线性摆角加速度计算和 leapfrog 积分；
- 主函数：从静止、偏离竖直 `0.25 rad` 开始，运行 50 步；加 `--impulse` 时在第 25 步施加一次 `1.0 rad/s` 角速度脉冲（默认关闭）；加入角度观测噪声，同时运行两个滤波器并输出 `pendulum_kf_log.csv`。可以通过 `--q-scale` / `--r-scale` 缩放 Q 与 R。

### 需要补全

需要补全两个函数：

1. `kalmanUpdate(old_state, observed_angle, measurement_covariance)`：EKF，每一步都在当前状态附近对非线性摆模型线性化；用预测协方差和 `Q` 传播协方差，再计算卡尔曼增益并更新状态和协方差。
2. `kalmanUpdateLinearizedAroundVertical(old_state, observed_angle, measurement_covariance)`：plain KF，在 θ = 0 处一次性线性化，使用常数状态转移矩阵 `F`，然后做同样的观测更新。

两个函数的观测量都只有角度，`H = [1, 0]`，测量协方差 R 由参数 `measurement_covariance` 传入，不要再用仿真里的真实噪声常数代替 R；返回新的 `KalmanState`。

完成后，估计角度应能跟踪真实角度，并比带噪声的观测更平滑。

### 运行与可视化

```bash
./pendulum_kf_student
python3 plot_pendulum_kf.py
```

`plot_pendulum_kf.py` 会读取 `pendulum_kf_log.csv`，绘制真实角度、观测角度、EKF 和 plain KF 的估计，以及角速度对比图；使用 `--impulse` 时，第 25 步的脉冲位置也会用虚线标出。若当前没有图形显示环境，则保存为 `pendulum_kf_result.png`。

---

## 必做：比较 plain KF 与 EKF

`pendulum_kf_student.cpp` 的主函数同时运行两个滤波器：

1. **plain KF**：在竖直平衡点转角 θ = 0 处一次性线性化，使用 sinθ ≈ θ，状态转移矩阵 `F` 为常数；
2. **EKF**：每一步都在当前估计附近重新线性化。

比较实验默认不加 `--impulse`，因此不会施加脉冲。先按默认参数运行，比较两种滤波器的角度/角速度估计曲线与角度 RMSE。然后把 `pendulum_kf_student.cpp` 中的初始偏离角度从 `0.25 rad` 改成 `1.0 rad`，把 `true_measurement_noise_std` 从 `0.03` 改成 `0.3 rad`。如果希望滤波器也知道新的噪声水平，再把 `filter_measurement_variance` 改成 `0.3 * 0.3`（或在默认初始方差上用 `--r-scale 100`）。`true_measurement_noise_std` 是仿真真实噪声，`filter_measurement_variance` 是滤波器使用的 R，两者相互独立。重新运行并对比，此时摆幅和噪声都更大，plain KF 与 EKF 的差异会明显放大。

---

## 必做：第 25 步速度脉冲与 Q/R 调节

加 `--impulse` 时，主函数会在第 25 步给真实摆状态施加一次固定的角速度脉冲（`impulse_rad_per_s = 1.0 rad/s`）；滤波器并不知道这次脉冲。运行并观察两个滤波器在脉冲后的跟踪情况。除了直接修改代码中的 `process_noise_angle`、`process_noise_rate`（Q 的对角线）和 `filter_measurement_variance`（滤波器使用的 R），也可以用命令行缩放参数：

```bash
./pendulum_kf_student --impulse --q-scale 100   # Q 放大 100 倍
./pendulum_kf_student --impulse --r-scale 10    # R 放大 10 倍
```

`--r-scale` 只缩放滤波器使用的 R，不改变仿真中加入的真实观测噪声 `true_measurement_noise_std`。因此可以让 R 与实际噪声不匹配，观察滤波器会怎样表现。

比较不同 Q/R 设置下脉冲后的估计曲线：

- Q 太小时，滤波器更相信模型，跟踪脉冲很慢；
- Q 增大后，响应更快，但也更容易跟随观测噪声抖动；
- R 增大后，滤波器更不相信观测，曲线更平滑但响应更滞后。

记录你的观察结果。

## 依赖

- C++17
- Eigen3
- Ceres Solver
- Python 3、NumPy、Matplotlib（仅用于绘图）

Ubuntu 上可用：

```bash
sudo apt install libeigen3-dev libceres-dev python3-numpy python3-matplotlib
```
