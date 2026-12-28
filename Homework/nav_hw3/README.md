# nav_hw3 导航作业：全向底盘随机路径仿真与 Nav2 MPC 控制器插件

这个包提供了一套已经写好的全向底盘仿真器、一个用到 `nav2_core::Controller`
接口的 MPC 控制器插件骨架，以及对应的 launch 和 RViz2 配置。学生需要完成插件
中的系统模型、参数读取和 Nav2 接口。

包名是 `nav_hw3_mpc_controller`。它不需要静态地图和激光雷达：仿真器在平面上产生
随机、不自交的路径，机器人是带速度限制和小控制延迟的全向底盘；控制器服务器
（Controller Server）只加载一个 MPC 控制器插件，不使用规划器、行为树或代价
地图。

## 目录结构

| 文件 | 作用 |
| --- | --- |
| `src/simulation_node.cpp` | 已完成。生成随机不自交路径，模拟全向底盘运动和速度指令延迟，发布 TF、里程计、真值位姿和 marker，并用 `/follow_path` action 把路径交给控制器服务器。 |
| `src/nav_hw3_mpc_controller.cpp` | **需要学生补全**。Nav2 控制器插件：读取配置、保存路径、计算速度指令。 |
| `src/mpc_solver.cpp` | **需要学生补全系统模型**。QP 的代价、约束和 OSQP 调用已经写好，只缺 `computeDynamics()` 中的离散模型矩阵。 |
| `include/nav_hw3_mpc_controller/...` | 插件和求解器的头文件，给出了状态/控制量定义和所有配置字段。 |
| `config/nav_hw3.yaml` | 仿真参数、Controller Server 和 local costmap 已经配置好；`FollowPath` 下的 MPC 参数由学生填写。 |
| `launch/nav_hw3.launch.py` | 已完成的 launch 文件。启动仿真器、独立的 Controller Server、Lifecycle Manager 和 RViz2。 |
| `rviz/nav_hw3.rviz` | 已完成的 RViz2 配置，显示机器人、参考路径和已经走过的轨迹。 |
| `nav_hw3_mpc_controller.xml` | 插件描述文件，把 `nav_hw3_mpc_controller::MpcController` 注册为 `nav2_core::Controller` 插件。 |

## 仿真器

机器人是一个半径为 `robot_radius` 的圆，可以在平面内沿机体系 x、y 方向平移并
绕 z 轴旋转。仿真器不加载地图，也不做碰撞检测。

### 输入

| 话题 | 类型 | 作用 |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 机体系线速度 `linear.x`、`linear.y` 和角速度 `angular.z`。超过 `max_linear_speed` / `max_angular_speed` 的分量会被限幅；经过 `control_delay` 秒后才真正生效；超过 `cmd_vel_timeout` 没有新指令会自动停车。 |

### 输出

| 话题 / TF | 类型 | 坐标系 | 含义 |
| --- | --- | --- | --- |
| `/odom` | `nav_msgs/msg/Odometry` | `odom` | 真值里程计，twist 在机体系下。 |
| `/ground_truth/pose` | `geometry_msgs/msg/PoseStamped` | `map` | 真值位姿。 |
| `/simulation/robot` | `visualization_msgs/msg/MarkerArray` | `map` | 机器人圆盘和朝向箭头。 |
| `/simulation/path` | `visualization_msgs/msg/MarkerArray` | `map` | 当前随机路径（绿色线）和终点（红色球）。 |
| `/simulation/trajectory` | `visualization_msgs/msg/MarkerArray` | `map` | 当前路径上已经走过的轨迹（橙色线）。 |
| TF `map -> odom` | 静态变换 | — | 完美定位下的单位变换。 |
| TF `odom -> base_link` | 动态变换 | — | 真值里程计位姿。 |

### 随机路径与控制器服务器的接口

仿真器在 `/follow_path` 上创建一个 action client，定期把新生成的
`nav2_msgs/action/FollowPath` 目标发给独立的 Controller Server。目标里只包含
路径，`controller_id`、`goal_checker_id` 和 `progress_checker_id` 都留空，由
Controller Server 使用唯一加载的插件。路径完成后（或失败后）仿真器会从机器人
当前位姿重新生成一条路径再发一次。

路径由若干随机折线段组成：每段长度在 `[path_step_min, path_step_max]` 内，相邻
线段转角不超过 `path_turn_max`，所有端点都在 `path_bounds` 范围内。生成过程中
会检查新线段与所有非相邻旧线段是否相交（包括端点接触和共线重叠），相交就重新
采样；整条路径会按 `path_resolution` 加密后发布。因此每条路径都不自交。

需要强调的是：Controller Server 本身只关心 `FollowPath` action 和 TF/里程计，
它并不知道路径是仿真器随机生成的。这与 nav_hw2 中由 BT Navigator 调用 Controller
Server 的方式不同，但插件接口（`configure`、`setPlan`、
`computeVelocityCommands`、`setSpeedLimit`）完全一样。

## MPC 控制器插件

### 状态、控制量和模型

全向底盘在平面上的模型用六个状态和三个控制量描述：

```text
x = [p_x, p_y, theta, v_x^W, v_y^W, omega]^T
u = [a_x^W, a_y^W, alpha]^T
```

其中 `p` 是 map 系位置，`theta` 是朝向，`v^W` 是世界系（map 系）线速度，
`omega` 是角速度；`a^W` 是世界系线加速度，`alpha` 是角加速度。采样周期为 `dt`
时，离散模型 `x_{k+1} = A x_k + B u_k` 为：

```text
p_x,k+1   = p_x,k   + v_x,k^W * dt + 0.5 * a_x,k^W * dt^2
p_y,k+1   = p_y,k   + v_y,k^W * dt + 0.5 * a_y,k^W * dt^2
theta,k+1 = theta,k + omega,k * dt + 0.5 * alpha,k * dt^2
v_x,k+1^W = v_x,k^W + a_x,k^W * dt
v_y,k+1^W = v_y,k^W + a_y,k^W * dt
omega,k+1 = omega,k + alpha,k * dt
```

学生只需要在 `MpcSolver::computeDynamics()` 中把这些方程翻译成 `A`（6×6）和
`B`（6×3）。这是整个求解器中唯一需要修改模型的地方。

### 优化问题

求解器在预测时域 `N = horizon` 上优化的代价为

```text
sum_{k=0..N}   (X_k - X_ref,k)^T Q (X_k - X_ref,k)
+ sum_{k=0..N-1} (U_k - U_ref,k)^T R (U_k - U_ref,k)
```

其中 `Q = diag(q_x, q_y, q_theta, q_vx, q_vy, q_omega)`，
`R = diag(r_ax, r_ay, r_alpha)`。约束包括：

- 初始状态 `X_0 = x_current`；
- 每一拍的动力学等式 `X_{k+1} = A X_k + B U_k`；
- 速度约束 `|v_x^W|, |v_y^W| <= max_linear_velocity`、
  `|omega| <= max_angular_velocity`；
- 加速度约束 `|a_x^W|, |a_y^W| <= max_linear_acceleration`、
  `|alpha| <= max_angular_acceleration`。

这些代价和约束都在 `mpc_solver.cpp` 的脚手架里构造好了。脚手架使用 OSQP：
`find_package(osqp_vendor)` 提供 OSQP 的库和头文件，求解器把 QP 写成 CSC 格式
后调用 `osqp_setup()` / `osqp_solve()`。使用 Clarabel 也可以完成作业，但本包的
脚手架和依赖已经按 OSQP 配置好，学生不需要更换求解器。

### 参考轨迹和坐标系

`MpcController::buildReference()` 已经实现：它找到机器人在路径上的最近投影点，
从该点沿路径按 `desired_linear_vel * dt` 向前采样 `N+1` 个参考状态，路径切线
方向作为参考朝向，参考速度取切线方向乘以 `desired_linear_vel`，接近终点后会
变成零。参考状态和模型一样使用 map 系（世界系）速度。

Nav2 的 `computeVelocityCommands()` 传入的 `geometry_msgs/msg/Twist` 是机体系
速度，插件输出的 `Twist` 也必须是机体系速度。因此学生需要在
`computeVelocityCommands()` 中做两次旋转：

```text
把里程计机体系速度变成世界系：
  v_x^W =  cos(theta) * v_x - sin(theta) * v_y
  v_y^W =  sin(theta) * v_x + cos(theta) * v_y

把 MPC 世界系速度指令变回机体系：
  v_x = cos(theta) * v_x^W + sin(theta) * v_y^W
  v_y = -sin(theta) * v_x^W + cos(theta) * v_y^W
```

求解器返回的是预测时域第一步的世界系速度 `[v_x^W, v_y^W, omega]`，所以插件
只需要按上面的逆变换填入 `TwistStamped`。角速度在两个坐标系下相同。

## 依赖安装与构建

在 ROS 2 Jazzy 下测试。`package.xml` 已经声明了 Nav2 的 controller server、
Nav2 插件接口、Eigen 和 OSQP 等依赖，可以直接用 `rosdep` 安装（其中
`ros-jazzy-osqp-vendor` 提供 OSQP）：

```bash
mkdir -p ~/ros2_ws/src
ln -s /absolute/path/to/nav_hw3 ~/ros2_ws/src/nav_hw3_mpc_controller

cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select nav_hw3_mpc_controller --symlink-install
source install/setup.bash
```

上面的 `rosdep install` 是在 `~/ros2_ws` 目录下执行的，所以使用
`--from-paths src`。如果你直接停在 `nav_hw3` 包目录里执行，则改用
`rosdep install --from-paths . --ignore-src -r -y`。

如果系统还没有初始化 `rosdep`，先按 ROS 2 官方文档执行 `sudo rosdep init` 和
`rosdep update`。

## 需要完成的作业

### 1. 填写 `MpcSolver::computeDynamics()`

在 `src/mpc_solver.cpp` 中，把上面给出的离散模型翻译成 `A` 和 `B`。注意：
`dt` 是 `config_.dt`，位置方程里有 `0.5 * dt^2`。文件里已经给出注释和占位实现，
完成时删掉占位代码即可。

### 2. 配置 MPC 参数

在 `config/nav_hw3.yaml` 的 `controller_server -> FollowPath` 下补充 MPC 参数。参数
名称见 `MpcConfig` 和 `MpcController::configure()` 中的注释，包括 `horizon`、
`dt`、`desired_linear_vel`、四个速度/加速度上限、六个状态权重和三个控制权重。

然后在 `MpcController::configure()` 中用
`nav2_util::declare_parameter_if_not_declared()` 声明这些参数，并把它们读进
`config_`。`MpcConfig` 里的默认值可以当作调试起点，但请确认你填写的 YAML 确实
被读取。

### 3. 实现 Nav2 接口

- `setPlan()`：保存 Controller Server 传来的路径。
- `computeVelocityCommands()`：按注释中的步骤，从输入位姿和速度构造状态，
  调用 `buildReference()` 和 `solver_->solve()`，再把世界系速度指令转回机体系
  返回 `TwistStamped`。注意空路径和求解失败时要抛出对应的
  `nav2_core::InvalidPath` / `nav2_core::NoValidControl`。
- `setSpeedLimit()`：处理百分比或绝对速度限制，更新
  `config_.desired_linear_vel` 并同步给 `solver_`。

完成 `configure()` 后，下面的参数校验和求解器创建代码已经可以使用。

### 4. 调参

启动后观察 RViz2：机器人应沿绿色路径运动，橙色线是已经走过的轨迹。常见问题：

- 路径拐角处被“抄近路”或振荡：增大 `q_x`、`q_y` 或 `horizon`，或者减小
  `desired_linear_vel`。
- 起步/拐弯太慢：增大加速度上限或减小 `r_ax`、`r_ay`。
- 求解失败或频率跟不上：减小 `horizon` 或增大 `dt`。
- 机器人不转向：检查 `q_theta`、`max_angular_velocity`，
  以及参考朝向是否已由 `buildReference()` 正确生成。
- 接近终点时过冲：确认参考速度在终点附近会变成零，并检查
  `controller_server.general_goal_checker` 的容差。

## 启动

```bash
ros2 launch nav_hw3_mpc_controller nav_hw3.launch.py
# 无界面运行时：
ros2 launch nav_hw3_mpc_controller nav_hw3.launch.py rviz:=false
```

launch 文件会启动：

1. `simulation_node`：仿真器；
2. `controller_server`：独立的 Nav2 Controller Server，加载
   `nav_hw3_mpc_controller::MpcController`；
3. `lifecycle_manager`：自动配置并激活 `controller_server`；
4. `rviz2`：使用 `rviz/nav_hw3.rviz`。

因为 Controller Server 是独立的，所以不需要 Planner Server、BT Navigator 或
Behavior Server；路径直接由仿真器通过 `/follow_path` action 发给它。

## RViz2 中应该看到什么

Fixed Frame 为 `map`。视图中应该有：

- 灰色网格；
- 绿色折线：仿真器给出的当前随机路径，末端有红色球标记终点；
- 橙色谱线：机器人从当前路径起点开始已经走过的轨迹（每条新路径会清空）；
- 蓝色圆盘和绿色箭头：机器人位置和朝向（`/simulation/robot`）。
- TF 树 `map -> odom -> base_link`。

## 排查问题

- **Controller Server 一直是 unconfigured**：确认 `lifecycle_manager` 已启动，
  `autostart: true`，且 `node_names` 里有 `controller_server`。
- **插件加载失败**：确认已经 `colcon build` 并 `source install/setup.bash`，
  且 `FollowPath.plugin` 写的是 `nav_hw3_mpc_controller::MpcController`。
- **找不到 OSQP 头文件或库**：确认已经执行
  `rosdep install --from-paths src --ignore-src -r -y`，其中 `osqp_vendor`
  提供 `osqp::osqp` 目标。
- **仿真器一直不发路径**：确认 Controller Server 已经激活并创建了
  `/follow_path` action；仿真器在 action server 就绪后才会发目标。
- **机器人不动但 action 正常**：检查 `setPlan()` 是否保存了路径、
  `computeVelocityCommands()` 是否返回了非零指令，以及 QP 是否求解成功。
- **轨迹不显示或路径不更新**：检查 `/simulation/path` 和
  `/simulation/trajectory` 是否有数据（`ros2 topic hz`），并确认 RViz 中对应的
  MarkerArray 显示已启用。
