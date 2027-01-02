# Aim HW3：非同轴偏置弹道 · 对称窗 MPC 轨迹规划 · 实弹打靶火控 (`Homework/aim_hw3/`)

本作业承接 **Aim HW2（SolvePnP + TF2 + 整车 EKF + 静态弹道基础）**，在 RViz 2 中构建了一套**带非同轴偏置枪管、真实控制延迟（20 ms）、发弹延迟（60 ms）与 17 mm 含风阻弹丸物理碰撞**的闭环打靶仿真环境。

## 编译与运行

```bash
source /opt/ros/jazzy/setup.bash
cd ~/tuto/Homework/aim_hw3
colcon build --symlink-install
source install/setup.bash

# 1. 运行你自己的实现（带 RViz 2 实时查看 3D 云台跟踪与实弹击打小陀螺）
ros2 launch aim_hw3 aim_hw3.launch.py

# 2. 无界面快速跑 15s 自动验收
ros2 launch aim_hw3 aim_hw3.launch.py rviz:=false

# 3. 预览参考答案效果
ros2 launch aim_hw3 aim_hw3.launch.py use_answer:=true run_student:=false
```

## 核心任务（`src/aim_commander_node.cpp`，Task 01 ~ Task 05）

1. **Task 01 (`solveTargetPointOffset`)**：调用 `computeMuzzleFK(yaw, pitch)` 结合预读取的 URDF 非同轴偏置 TF 链（`y = +0.10 m, x = +0.36 m, z = +0.05 m`），完成**外层枪口偏置 + 内层 17 mm 空气阻力迭代**。
2. **Task 02 (`solveMovingLead`)**：补全 `delay + t_fly` 动目标提前量外迭代，直至 `|t_fly_new - t_fly| < 1e-6 s`。
3. **Task 03 (`selectTargetArmor`)**：补全 4 装甲板选板逻辑（直瞄最正对板 vs 提前等待下一板 + 迟滞防抖）。
4. **Task 04 (`planGimbalMpc`)**：构造对称时间窗 `[-HALF_HORIZON * dt, +HALF_HORIZON * dt]` 参考轨迹，调用 `yaw_solver_` 与 `pitch_solver_` 求解并提取中点 `(angle, vel, acc)` 三量前馈。
5. **Task 05 (`checkFireControl`)**：实现双提前量（`kControlDelay` vs `kShootDelay`）+ 三重火控门控（切板过渡误差、云台到位误差、装甲板朝向夹角）。

## 自动验收标准

仿真器运行至 `t = 15.0 s` 自动评判：
- 发射弹丸数 `>= 20` 发；
- 真实 3D 装甲板碰撞命中率 `>= 75%`；
- 终端输出 `[PASS] Aim HW3 验收通过！`。
