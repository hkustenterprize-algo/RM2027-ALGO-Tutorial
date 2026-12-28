# T4 课后作业：11M 小巴转弯 EKF & 一维小车带约束 MPC

本次作业零额外依赖（仅需 C++17 与 Eigen3），拆成两个独立可执行程序，分别巩固 **EKF 非线性状态估计** 与 **MPC 滚动时域闭环 + 自主调参**。

> **学习提示**：本次作业的 `TODO` 填空本身代码量不大，但除了把空填完跑出 `[PASS]`，**强烈建议大家把 `src/ekf_task.cpp`、`src/mpc_task.cpp` 以及 `include/simple_mpc.hpp` 的完整代码从头到尾读一遍**，把 EKF 的“预测 → 雅可比 → 更新”闭环和 MPC 的“建预测矩阵 → 求解 → 只执行第一步”的完整流程真正吃透，后面实战中（自瞄云台规划、导航底盘控制）都会反复用到。

---

## 编译

```bash
cd ~/tuto/Homework/hw4
cmake -B build && make -C build
```

---

## Part 1：11M 小巴转弯 EKF（`src/ekf_task.cpp`）

### 场景设定
- 小巴在二维平面内做匀角速度转弯（状态 $\mathbf{x} = [x, y, v, \theta, \omega]^T$，共 5 维）；
- 传感器每 `0.1 s` 只能测到带噪声的 GPS 坐标 $(x, y)$，**车头朝向角 $\theta$ 无法直接测量**；
- 你需要借助 EKF 的非线性运动预测与局部雅可比矩阵，把噪声抖动的 GPS 轨迹抹平，并间接推算出准确的车头朝向角 $\theta$。

### 你的任务
打开 `src/ekf_task.cpp`，补全两处 `TODO`：
- **Task 01（`predictState`）**：补全 5 维非线性运动学状态预测 $f(\mathbf{x})$；
- **Task 02（`computeJacobianF`）**：补全对应的 $5\times 5$ 雅可比矩阵 $\mathbf{F}_k = \left.\frac{\partial f}{\partial \mathbf{x}}\right|_{\hat{\mathbf{x}}}$。

### 运行与可视化
```bash
./build/ekf_task
python3 scripts/plot_hw4.py
```

### 预期效果
- 终端输出：EKF 位置 RMSE 明显低于原始 GPS 噪声，且 `< 0.35 m`（显示 `[PASS]`）；
- 生成图像 `output/t4_ekf_result.png`：左图绿线（EKF 轨迹）紧贴黑色虚线（真实转弯轨迹），明显平滑于红色 GPS 散点；右图蓝线（EKF 估计的 $\theta$）即使没有角度传感器也能紧紧贴合真实朝向角。

![Part 1 EKF 预期效果](demo/expected_ekf.png)

---

## Part 2：一维小车带约束 MPC 精准刹停（`src/mpc_task.cpp`）

### 场景设定
- 一维小车从原点 $p_0 = 0\text{ m}$、初速度 $v_0 = 5\text{ m/s}$ 出发，参考轨迹要求**先以 $5\text{ m/s}$ 巡航冲向 $10\text{ m}$ 停车线，进入刹车区后减速并稳稳停在 $10\text{ m}$ 处**；
- 物理红线：速度 $|v| \le 6\text{ m/s}$，加减速 $|a| \le 3\text{ m/s}^2$；
- 带约束的 MPC 优化求解器已为你封装在 `include/simple_mpc.hpp`（`SimpleMPCSolver::solve`）中，你只需要搭好滚动时域闭环并自己动手调参。

### 你的任务
打开 `src/mpc_task.cpp`，完成两项任务：
- **Task 03（补全滚动时域闭环，约 8 行）**：
  1. 构造未来 `cfg.N` 步的参考轨迹序列 `x_ref`（具体分段规则见代码内注释）；
  2. 调用 `solver.solve(x_cur, x_ref, u_prev)` 求解未来 `N` 步最优加速度序列 `u_seq`；
  3. 体现 **Receding Horizon（滚动时域）**：只取第一步 `u_seq(0)` 并限幅到 `[-cfg.a_max, cfg.a_max]` 下发给仿真小车，下一拍重新规划。
- **Task 04（自主调参与四组对比实验）**：
  - 注意：`mpc_task` 的**默认参数是故意没调好的短视配置**——补完 Task 03 直接跑 `./build/mpc_task`，你会看到小车根本看不到前面的停车线，一直猛冲到最后才急刹，直接冲过 `10 m` 停车线（终端提示未达标）。
  - 请你通过命令行参数（`--N`、`--q_pos`、`--q_vel`、`--r_acc`、`--r_dacc`）**自己摸索并调出一组达标参数**，让终端打印 `[PASS]`，保存为 `--tag tuned`；
  - 再分别跑出三组典型“翻车”对比实验并画图：
    1. **视野太短**（`--tag short_N`）：刹车太晚、冲过 `10 m` 停车线；
    2. **控制权重过大**（`--tag large_r`）：舍不得踩重刹、滑行超调；
    3. **位置权重太小 / 速度权重过大**（`--tag early_stop`）：过早猛刹、还没到 `10 m` 就提前停住。
  - 最后用 3~4 句话总结自己调参时观察到的规律。

### 运行与可视化
```bash
# 1. 先直接跑一遍默认（未调好）参数，观察“短视晚刹”现象
./build/mpc_task --tag short_N

# 2. 自己摸索调整参数，直到终端输出 [PASS]（具体数值请自行尝试）
./build/mpc_task --N <你的值> --q_pos <你的值> --q_vel <你的值> --r_acc <你的值> --tag tuned

# 3. 故意把控制权重 r_acc 调大，观察“舍不得踩重刹”
./build/mpc_task --N <你的达标N> --r_acc <较大的值> --tag large_r

# 4. 故意把 q_pos 调小、q_vel 调大，观察“过早刹停、没到终点”
./build/mpc_task --N <你的达标N> --q_pos <较小的值> --q_vel <较大的值> --tag early_stop

# 5. 生成四组曲线对比图 output/t4_mpc_result.png
python3 scripts/plot_hw4.py
```

### 预期效果
- 调参达标指标：最终位置接近 `10.0 m`（误差 `< 0.15 m`）、最终速度接近 `0 m/s`（`< 0.15 m/s`）、超调 `< 0.25 m`（终端显示 `[PASS]`）；
- 对比图（`output/t4_mpc_result.png`）：
  - **绿线（调好后 `PASS`）**：提前看到停车线，严格遵守 $\pm 3\text{ m/s}^2$ 物理红线，早早减速、丝滑停在 `10 m` 几乎零超调；
  - **红虚线（视野太短 `short_N`）**：前期一直盲目巡航，临近停车线才急刹，刹车太晚冲过 `10 m` 线大幅超调再倒回；
  - **蓝点划线（控制权重过大 `large_r`）**：虽然提前看到了停车线，但舍不得用力踩刹车（加速度曲线明显平缓），滑行冲过 `10 m` 线产生超调；
  - **橙点线（速度权重过大 / 位置权重过小 `early_stop`）**：一看到减速区就过早踩死刹车，还没到 `10 m` 线就提前停住。

![Part 2 MPC 预期效果](demo/expected_mpc.png)


增大预测步数N能让小车提前规划减速，避免刹车过晚。增大加速度惩罚权重r_acc会使控制更加平缓。减小位置权重q_pos和增大速度权重q_vel会使小车优先满足速度要求，出现提前停车的现象。  