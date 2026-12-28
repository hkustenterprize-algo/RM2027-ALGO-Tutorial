# nav_hw2 导航作业：从零配置 Nav2 导航栈

这个包提供了一套已经写好的二维机器人仿真器，学生需要在它的基础上从零配置
Nav2 导航栈：填写内层 launch 文件、参数文件，并用 RViz2 给机器人发目标和设置
初始位姿。

包名是 `nav_hw2_navigation`。地图使用与 nav_hw1 相同的 Logo 源文件，但按 2 倍物理尺寸
重新生成为 600 × 600 像素（0.05 m/cell，30 m × 30 m），没有使用符号链接。
这样 R 标志里原本过窄的开口足够让机器人通过。

仿真、RViz2 配置、外层 launch 文件和构建文件已经完成；内层 launch 文件和
`config/nav_hw2.yaml` 中与 Nav2 相关的部分由学生补全。

## 目录结构

| 文件 | 作用 |
| --- | --- |
| `src/simulation_node.cpp` | 已完成。加载地图、模拟机器人运动/碰撞/二维激光雷达，发布 TF、里程计、真实位姿、先验地图和机器人 marker。 |
| `launch/nav_hw2_navigation.launch.py` | **外层 launch**。启动仿真节点，然后 include 内层 launch。 |
| `launch/nav_hw2_nav2.launch.py` | **内层 launch**。由学生填写 Nav2 节点，RViz2 已配置好，Controller Server 已作为示例写好。 |
| `config/nav_hw2.yaml` | **参数文件**。仿真参数和 Controller Server/local_costmap 已配置；其余 Nav2 节点由学生填写。 |
| `rviz/nav_hw2.rviz` | 已完成的 RViz2 配置，显示地图、全局/局部代价地图、机器人、激光和路径。 |
| `map/` | 从 nav_hw1 的 Logo 源文件按 2 倍物理尺寸重新生成的 600 × 600 静态地图。 |

## 仿真器

仿真器把机器人建模为半径 `robot_radius` 的圆。它订阅：

| 话题 | 类型 | 作用 |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 线速度 `linear.x`、`linear.y` 和角速度 `angular.z`。超过 `cmd_vel_timeout` 没有新指令会自动停车。 |
| `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | RViz2 的 **2D Pose Estimate** 工具发来的位姿。仿真器把机器人放到该位姿，并清零当前速度。 |

仿真器发布：

| 话题 / TF | 类型 | 坐标系 | 含义 |
| --- | --- | --- | --- |
| `/map` | `nav_msgs/msg/OccupancyGrid` | `map` | 静态二维地图，供 RViz 显示和检查使用；Nav2 的全局代价地图不使用这个话题，而是使用下面的 `/simulation/prior_map`。 |
| `/scan` | `sensor_msgs/msg/LaserScan` | `base_link` | 10 Hz、360 线的模拟二维激光雷达。 |
| `/odom` | `nav_msgs/msg/Odometry` | `odom` | 真值里程计，线/角速度在机体系下。 |
| `/ground_truth/pose` | `geometry_msgs/msg/PoseStamped` | `map` | 真值定位（机器人真实位姿）。 |
| `/simulation/robot` | `visualization_msgs/msg/MarkerArray` | `map` | RViz2 中显示的机器人圆盘和朝向箭头。 |
| `/simulation/prior_map` | `nav_msgs/msg/OccupancyGrid` | `map` | 仿真器发布的**先验地图**（prior map），内容就是原始占据地图（`0` 空闲，`100` 占据）；**不发布局部代价地图**。 |
| TF `map -> odom` | 静态变换 | — | 完美真值定位下为单位变换。 |
| TF `odom -> base_link` | 动态变换 | — | 真值里程计位姿。 |

碰撞检测把机器人当作半径为 `robot_radius` 的圆，判断机器人中心到占据栅格中心
的距离；这跟 Nav2 代价地图使用 `robot_radius` 的约定一致。机器人朝墙运动时，
仿真器会拒绝平移并尝试沿还能通行的轴滑动；原地旋转不会改变圆形机器人的碰撞
状态，因此仍然允许。若 `/initialpose` 给出的位置与障碍物相交，会把它挪到最近的、
不碰撞的空闲栅格中心，并打印警告。

Nav2 需要的 `map -> odom -> base_link` TF 树、`/scan`、`/odom` 和先验地图
`/simulation/prior_map` 都由仿真器提供。因此不需要再启动 `map_server`。

注意：仿真器的 `/simulation/prior_map` 只包含原始占据地图，没有膨胀代价。
学生需要在 Planner Server 的 `global_costmap` 中用 `StaticLayer` 读取这个话题，
再配置 `InflationLayer`。Nav2 的全局代价地图随后会发布在
`/global_costmap/costmap`，RViz2 默认显示的就是这一份。也可以在 RViz 中打开
“Prior Map (simulation)” 查看仿真器给出的原始地图。

## 依赖安装与构建

在 ROS 2 Jazzy 下测试。可以直接用 `apt` 一行安装全部 Nav2 依赖（国内网络推荐，避免 `rosdep` 超时）：

```bash
sudo apt update && sudo apt install -y ros-jazzy-navigation2 ros-jazzy-nav2-bringup
```

然后创建工作区、软链接本作业包并构建（把下面路径替换为你本地的 `Homework/nav_hw2` 路径）：

```bash
mkdir -p ~/ros2_ws/src
ln -s ~/tuto/Homework/nav_hw2 ~/ros2_ws/src/nav_hw2_navigation

cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
# 若未通过上面的 apt 安装，也可用 rosdep 自动安装 package.xml 中的依赖：
# rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select nav_hw2_navigation --symlink-install
source install/setup.bash
```

## 需要完成的作业

### 1. 填写 `launch/nav_hw2_nav2.launch.py`

内层 launch 文件已经导入好 launch 工具、配置文件和 RViz2 配置，Controller Server
也已经写好，可以作为模板。请补全并启动以下节点，然后加入最后的
`LaunchDescription` 列表：

1. **Nav2 Lifecycle Manager**：`nav2_lifecycle_manager/lifecycle_manager`。
   在 `node_names` 中列出你启动的所有 lifecycle server（例如
   `planner_server`、`controller_server`、`behavior_server`、`bt_navigator`），
   并设置 `autostart: true`。
2. **Nav2 Planner Server**：`nav2_planner/planner_server`。
3. **Nav2 Controller Server**：`nav2_controller/controller_server`，已经作为示例
   配置好。
4. **Nav2 BT Navigator**：`nav2_bt_navigator/bt_navigator`。请给
   `default_nav_to_pose_bt_xml` 参数指定 Nav2 自带的默认行为树：
   `nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml`
   （注意 ROS 2 Jazzy 中的准确文件名是 `navigate_..._w_...`，请勿拼错）。需要自己构造这个
   文件路径并传给参数。
5. **Nav2 Behavior Server**：`nav2_behaviors/behavior_server`。
6. **RViz2**：已经写好，使用 `rviz/nav_hw2.rviz`。可以在启动时用
   `rviz:=false` 关闭。

启动前注意：Lifecycle Manager 的 `node_names` 必须和各个 Node 的 `name` 完全一致，
否则对应节点会一直处于 `unconfigured` 状态。

### 2. 填写 `config/nav_hw2.yaml`

参数文件里 `simulation_node`、`local_costmap` 和 `controller_server` 已经配置好，
Controller Server 可以作为其他 Nav2 节点的示例。请补全：

- **`global_costmap`**：给 Planner Server 配置全局代价地图。用 `StaticLayer`
  读取仿真器的先验地图（原始占据地图），例如设置
  `map_topic: /simulation/prior_map` 和
  `map_subscribe_transient_local: true`，再添加 `InflationLayer`。参数和仿真
  保持一致（`resolution: 0.05`、`robot_radius: 0.20`，膨胀半径可设为 `1.0`；地图原点与尺寸由 `StaticLayer` 订阅 `/simulation/prior_map` 自动对齐）。
- **`planner_server`**：配置 Theta* planner 插件：

  ```yaml
  planner_plugins: [GridBased]
  GridBased:
    plugin: nav2_theta_star_planner::ThetaStarPlanner
  ```

  其余 Theta* 参数（`how_many_corners`、`w_euc_cost`、`w_traversal_cost` 等）可以
  参考 Nav2 文档自行调整。
- **`controller_server`**：已经作为示例配置好。请使用 RPP controller 插件：

  ```yaml
  plugin: nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
  ```

- **`behavior_server`**：配置 Nav2 自带的 Spin、BackUp 和 Wait 行为：

  ```yaml
  behavior_plugins: [spin, backup, wait]
  spin:
    plugin: nav2_behaviors::Spin
  backup:
    plugin: nav2_behaviors::BackUp
  wait:
    plugin: nav2_behaviors::Wait
  ```

  还要补全 behavior server 的 `local_frame`、`global_frame`、`robot_base_frame`、
  代价地图话题和服务等参数。
- **`bt_navigator`**：配置 `global_frame`、`robot_base_frame`、`odom_topic`、
  `navigators`，并在 launch 中把默认行为树路径传给
  `default_nav_to_pose_bt_xml`。

完成以上修改后，从外层 launch 启动即可带起整套导航栈：

```bash
ros2 launch nav_hw2_navigation nav_hw2_navigation.launch.py
# 无界面运行时：
ros2 launch nav_hw2_navigation nav_hw2_navigation.launch.py rviz:=false
```

## RViz2 基本操作

RViz2 启动后 Fixed Frame 应为 `map`。视图中应该能看到：

- 白色/灰色的静态地图；
- 全局代价地图（Nav2 的 `/global_costmap/costmap`）；
- 局部代价地图（Nav2 的 `/local_costmap/costmap`，机器人周围的滚动窗口）；
- 蓝色圆盘加绿色箭头的机器人（`/simulation/robot`）；
- 白色激光点（`/scan`）；
- 绿色全局路径（`/plan`）。

基本操作：

- **缩放**：鼠标滚轮。
- **平移视角**：在当前 Top-Down 视图中按住鼠标左键拖动；也可以使用工具栏的
  **Move Camera** / **Focus Camera** 工具。
- **旋转/选点工具**：工具栏中的 **Interact**、**Select**、**Measure** 等。
- **设置机器人位姿**：点击工具栏的 **2D Pose Estimate**（快捷键通常为 `P`），
  在地图上按住左键拖动，箭头方向就是机器人朝向。松开后 RViz 会发布
  `/initialpose`，仿真器会把机器人放到该位姿。请选择空闲区域，否则机器人会被
  挪到最近的空闲栅格。
- **给导航栈发目标**：点击工具栏的 **Nav2 Goal**（本配置使用
  `nav2_rviz_plugins/GoalTool`，快捷键为 `G`），在地图上点击并拖动确定目标位置
  和朝向，松开后目标会发送到 `/navigate_to_pose` action。也可以在
  **Navigation 2** 面板中查看导航状态。

RViz2 自带的普通 **2D Goal Pose** 工具只发布 `/goal_pose` 话题，Nav2 的
`bt_navigator` 默认不订阅这个话题，所以本配置使用 Nav2 的 Goal 工具和
**Navigation 2** 面板。给完目标后，规划出的全局路径会显示为绿色，机器人会跟踪
路径运动。

## 测试仿真器

可以先不开 Nav2，只检查仿真器：

```bash
ros2 launch nav_hw2_navigation nav_hw2_navigation.launch.py rviz:=false

ros2 topic hz /scan
ros2 topic echo --once /ground_truth/pose
ros2 topic hz /odom
ros2 run tf2_ros tf2_echo map base_link
```

手动测试速度指令和碰撞：

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.5, y: 0.0}, angular: {z: 0.0}}"
```

机器人最多运动 `cmd_vel_timeout` 秒后自动停下。让机器人持续朝墙走，可以看到
碰撞阻止平移。

## 排查问题

- **RViz 中没有地图或机器人**：确认仿真节点已经启动，Fixed Frame 是 `map`，并
  检查 `/map`、`/simulation/robot` 是否发布。
- **Nav2 节点一直是 unconfigured**：检查 Lifecycle Manager 是否启动、
  `autostart` 是否为 `true`、`node_names` 是否和 Node 名字一致。
- **Planner Server 报找不到 planner 插件**：确认已经用 `rosdep` 安装了
  `nav2_theta_star_planner`，插件类型写的是
  `nav2_theta_star_planner::ThetaStarPlanner`。
- **Controller 不产生 `/cmd_vel`**：检查 RPP 插件是否加载、local_costmap 是否
  有 `/scan` 数据和 `odom -> base_link` TF，以及机器人是否已经得到目标。
- **BT Navigator 报找不到 behavior tree**：Jazzy 里的默认文件名是
  `navigate_to_pose_w_replanning_and_recovery.xml`（注意是 `navigate_..._w_...`），
  确认路径存在。
- **越靠近墙越慢或停在墙前**：检查 global/local costmap 的
  `inflation_radius`、`cost_scaling_factor` 和控制器参数，必要时减小膨胀半径。
- **点击 2D Pose Estimate 后机器人没动**：确认仿真节点订阅了 `/initialpose`，
  以及发布该话题的 RViz 工具使用的是 `/initialpose`。
