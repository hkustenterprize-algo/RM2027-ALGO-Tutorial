# 小作业 6 示例解答：手写 ICP 与卡尔曼滤波观测摆

本目录是 `RM2027-ALGO-Tutorial/Homework/hw6/` 的示例解答。学生版骨架和 TODO 说明仍在原目录中。

- `icp_solution.cpp`：完成后的手写 ICP。匹配和优化只使用 Eigen 与 Ceres。
- `pendulum_kf_solution.cpp`：完成后的摆角卡尔曼滤波观测（在预测步对非线性摆模型做线性化）。
- `plot_icp.py`、`plot_pendulum_kf.py`：绘图脚本。

## 1. 手写 ICP：`icp_solution.cpp`

示例解答包含：

- `generate_shape()`：生成 1000 个单位边长四面体表面点，再加上 300 个半径 1/5、球心位于一条棱 3/4 处的球面点；每次调用使用相同随机种子，然后按给定旋转和平移变换。
- `RigidAlignmentCost`：目标函数残差为 `rotated(source) + translation - target`，使用 Ceres 自动微分。
- `solve_rigid_alignment()`：Ceres 的 `Problem`、残差块、求解器和旋转向量/四元数转换。
- `icp_matching()`：暴力最近邻搜索、对应点匹配、调用 Ceres 求解，并迭代直到旋转和平移变化足够小。
- 主函数对多组小旋转、小平移打印真值变换、ICP 结果、旋转的测地距离误差和平移误差，并输出 `icp_results.csv`。

构建与运行：

```bash
make
./icp_solution
python3 plot_icp.py
```

`plot_icp.py` 会读取 `icp_results.csv`，交互式显示每组变换的 target 与 ICP 对齐结果；没有图形显示环境时会保存为 `icp_result.png`。

## 2. 卡尔曼滤波观测摆：`pendulum_kf_solution.cpp`

示例解答使用扩展卡尔曼滤波（EKF）：

- 用非线性摆模型在当前估计处线性化，得到状态转移矩阵 `F`；
- 预测状态和协方差；
- 观测只有摆角，`H = [1, 0]`，测量协方差 R 由 `measurement_covariance` 参数传入；
- 用卡尔曼增益更新状态和协方差。

示例同时运行一个 plain KF：在竖直平衡点 θ = 0 附近一次性线性化 sinθ ≈ θ，得到常数状态转移矩阵 `F`，不再每步更新雅可比。两个滤波器使用同一组含噪角度观测；CSV 额外输出 `vertical_kf_*` 列。默认参数下两者角度 RMSE 约为 `0.01566` 和 `0.01567 rad`，比较接近。

仿真从静止、偏离竖直 0.25 rad 开始，使用 leapfrog 积分非线性摆，运行 50 步，每步观测角度并加入高斯噪声。加 `--impulse` 时，第 25 步会给真实状态施加一次 `1.0 rad/s` 的角速度脉冲（滤波器不知道）；默认关闭，避免影响前面的对比实验。输出 `pendulum_kf_log.csv`。

构建与运行：

```bash
./pendulum_kf_solution
python3 plot_pendulum_kf.py
```

`plot_icp.py` 和 `plot_pendulum_kf.py` 在没有 `DISPLAY` 时会把图像保存为 PNG，在有图形环境时会弹出交互窗口。

## 必做：比较 plain KF 与 EKF

比较实验默认不加 `--impulse`，因此不会施加脉冲。把 `pendulum_kf_solution.cpp` 中的初始角度从 `0.25 rad` 改成 `1.0 rad`，把 `true_measurement_noise_std` 从 `0.03` 改成 `0.3`；如果希望滤波器也知道新的噪声水平，再把 `filter_measurement_variance` 改成 `0.3 * 0.3`（或在默认 R 上用 `--r-scale 100`）。`true_measurement_noise_std` 只控制仿真真实噪声，`filter_measurement_variance` 只控制滤波器使用的 R。然后重新运行并查看 `plot_pendulum_kf.py` 的曲线对比。较大的摆幅会让 sinθ ≈ θ 的线性化误差明显增加，较大的观测噪声也会让两种滤波器的差异更容易观察。示例中实测角度 RMSE 约为：EKF `0.0581 rad`，vertical KF `0.1506 rad`，二者差异比默认参数明显增大。

## 第 25 步速度脉冲与 Q/R 实验

用 `--impulse` 打开第 25 步的 `1.0 rad/s` 角速度脉冲；运行 `./pendulum_kf_solution --impulse` 后对比两种滤波器在脉冲后的跟踪。可以再加上其他命令行参数缩放 Q 和 R：

```bash
./pendulum_kf_solution --impulse --q-scale 100   # Q 放大 100 倍
./pendulum_kf_solution --impulse --r-scale 10    # R 放大 10 倍
```

也可以直接修改 `process_noise_angle`、`process_noise_rate`（Q 的对角线）和 `filter_measurement_variance`（滤波器使用的 R）。`--r-scale` 只缩放 KF 的 R，不会改变仿真中加入的真实观测噪声 `true_measurement_noise_std`。Q 太小时脉冲后的响应慢，Q 增大后响应更快但更容易跟噪声抖动；R 增大后曲线更平滑但跟踪滞后。

## 依赖

- C++17
- Eigen3
- Ceres Solver
- Python 3、NumPy、Matplotlib

Ubuntu 上可用：

```bash
sudo apt install libeigen3-dev libceres-dev python3-numpy python3-matplotlib
```
