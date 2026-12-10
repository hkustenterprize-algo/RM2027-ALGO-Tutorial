# 小作业 2：哨兵姿态通信与监控

## 目标

练习 C++ 类、头文件与源文件分离，以及 ROS 2 中多个节点通过话题协作。延续小作业 1，参考 [比赛规则手册](../RoboMaster%202027%20机甲大师超级对抗赛比赛规则手册V1.0.0（20261015）.pdf) 5.7.2 节，用模拟输入实现哨兵姿态切换和监控；不需要真实机器人或仿真器。

## 任务

创建一个名为 `sentry_sim_pkg` 的 ROS 2 C++ 包，实现三个独立节点：

```text
command_simulator  -- /sentry/request -->  sentry_controller  -- /sentry/result -->  sentry_monitor
```

### 1. 指令模拟节点 `command_simulator`

- 每 2 秒发布一条请求到 `/sentry/request`，消息类型为 `std_msgs::msg::Int32MultiArray`。
- 约定 `data` 恰好包含两个整数：`[模拟时间（秒）, 目标姿态编号]`。姿态编号为 `0 = MOVE`、`1 = ATTACK`、`2 = DEFENSE`。
- 使用下表数据，按顺序发布，发布完后循环。每循环一次，**所有模拟时间加 20 秒**：第二轮为 `20、23、25、29、30、35`，以此类推。模拟时间不代表消息实际发送间隔。
- 每次发布时打印模拟时间和目标姿态。

| 第一轮模拟时间（秒） | 请求姿态 | 预期结果 | 处理后姿态 |
|---:|---|---|---|
| 0 | `ATTACK` | 成功 | `ATTACK` |
| 3 | `DEFENSE` | 冷却中 | `ATTACK` |
| 5 | `DEFENSE` | 成功 | `DEFENSE` |
| 9 | `MOVE` | 冷却中 | `DEFENSE` |
| 10 | `MOVE` | 成功 | `MOVE` |
| 15 | `DEFENSE` | 成功 | `DEFENSE` |

### 2. 姿态控制节点 `sentry_controller`

- 订阅 `/sentry/request`，维护当前姿态、上次成功切换的模拟时间和上一条有效请求的模拟时间。初始姿态为 `MOVE`。
- 本作业约定第一次切换请求不受冷却限制；之后两次**成功**切换之间至少间隔 5 秒，恰好 5 秒时可以切换。
- 请求当前已有的姿态时，判定为无需切换；否则，若仍在冷却中则拒绝切换。两种情况下都不改变当前姿态或上次成功切换的时间。
- 对每条有效请求向 `/sentry/result` 发布一条 `std_msgs::msg::String`，格式如下；姿态字段始终表示处理后的当前姿态：

  ```text
  ACCEPTED ATTACK
  REJECTED_COOLDOWN ATTACK
  REJECTED_SAME_MODE MOVE
  ```

  例如表中第二条请求的结果是 `REJECTED_COOLDOWN ATTACK`。每次处理请求时打印模拟时间、目标姿态和结果。
- 请求必须恰好包含两个整数，模拟时间非负且不早于上一条有效请求，姿态编号为 `0`、`1` 或 `2`。无效请求应打印警告，不发布结果，也不改变姿态、上次成功切换时间或上一条有效请求时间。
- 这是对规则的简化：不要求计算姿态效果、强化姿态或累计时间衰减。

### 3. 监控节点 `sentry_monitor`

- 订阅 `/sentry/result`，打印每条可识别的结果。
- 每收到 6 条可识别的结果，打印这一批的成功和拒绝次数，然后将本批计数清零。`ACCEPTED` 计为成功，`REJECTED_COOLDOWN` 和 `REJECTED_SAME_MODE` 计为拒绝。
- 仅接受上述三种结果类型和 `MOVE`、`ATTACK`、`DEFENSE` 三种姿态组成的消息；格式或内容不认识时打印警告，不计入本批。

三个节点分别用类实现，将类的声明放在 `.hpp` 中、定义放在 `.cpp` 中，参考本讲的 `hello_pkg`。在关键代码处添加简短注释，说明发布者、定时器和订阅回调的作用。三个节点的发布者和订阅者均使用队列长度 `10`。

## 创建与构建

以本目录 `Homework/hw2` 作为 ROS 2 工作空间：

```bash
source /opt/ros/jazzy/setup.bash
cd /path/to/tuto/Homework/hw2  # 替换为本仓库的实际路径
mkdir -p src
cd src
ros2 pkg create sentry_sim_pkg --build-type ament_cmake --dependencies rclcpp std_msgs
cd ..
colcon build --packages-select sentry_sim_pkg
source install/setup.bash
```

创建包后，需要自行编写节点，并修改 `CMakeLists.txt`，使三个可执行文件都能构建和安装。每次修改代码后重新运行 `colcon build`；在新的终端运行前，先加载 ROS 2 环境和本工作空间的 `install/setup.bash`。

## 验收

分别在三个已加载环境的终端运行，建议先启动监控和控制节点，再启动模拟节点：

```bash
ros2 run sentry_sim_pkg sentry_monitor
```

```bash
ros2 run sentry_sim_pkg sentry_controller
```

```bash
ros2 run sentry_sim_pkg command_simulator
```

- 从第一条请求开始观察，确认每条结果与表格一致。连续运行到第二轮，确认模拟时间继续递增，第二轮的成功与拒绝顺序不变。
- 监控节点完整接收到每批连续的 6 条结果时，应输出成功 `4` 次、拒绝 `2` 次。节点只处理启动后收到的消息，不要求补收启动前的消息；若观察期间丢失消息，重新观察完整的连续 6 条结果。
- 停止模拟节点和控制节点，重新启动控制节点以重置状态。在另一个已加载环境的终端手动发布：

  ```bash
  ros2 topic pub --once /sentry/request std_msgs/msg/Int32MultiArray "{data: [0, 1]}"
  ros2 topic pub --once /sentry/request std_msgs/msg/Int32MultiArray "{data: [3, 2]}"
  ros2 topic pub --once /sentry/request std_msgs/msg/Int32MultiArray "{data: [5, 2]}"
  ```

  确认依次得到 `ACCEPTED ATTACK`、`REJECTED_COOLDOWN ATTACK`、`ACCEPTED DEFENSE`。也可在另一个终端运行 `ros2 topic echo /sentry/result` 检查。
- 再发送无效请求（例如 `{data: [6, 9]}`），确认控制节点打印警告且不发布结果。

## Bonus 1：组件化节点

在保留三个独立可执行节点的同时，将模拟节点和控制节点各实现为一个组件，放在 `sentry_sim_pkg` 中：

- 组件类分别命名为 `hw2::CommandSimulatorComponent` 和 `hw2::SentryControllerComponent`，功能、话题及消息类型与基础作业一致。
- 构造函数接收 `const rclcpp::NodeOptions &`，并传给 `rclcpp::Node`。
- 在源文件中使用 `RCLCPP_COMPONENTS_REGISTER_NODE` 注册组件，不为组件编写 `main`。
- 在 `package.xml` 和 `CMakeLists.txt` 中配置 `rclcpp_components` 依赖，将组件编译为共享库、注册并安装。

`RCLCPP_COMPONENTS_REGISTER_NODE` 注册组件类，并不会直接启动节点；需要由组件容器加载。构建后在一个终端启动容器：

```bash
ros2 run rclcpp_components component_container
```

在另一个已加载环境的终端中加载组件并检查：

```bash
ros2 component load /ComponentManager sentry_sim_pkg hw2::SentryControllerComponent
ros2 component load /ComponentManager sentry_sim_pkg hw2::CommandSimulatorComponent
ros2 component list
```

再运行基础作业的 `sentry_monitor`，确认它能收到组件产生的结果。验收时不要同时运行基础作业的模拟节点或控制节点，以免重复发布。

## Bonus 2：自定义请求消息

创建独立的接口包 `sentry_sim_interfaces`，在其中定义 `msg/PostureRequest.msg`：

```text
int32 time_sec
int32 posture
```

其中 `time_sec` 为模拟时间，`posture` 使用基础作业的姿态编号。配置 `rosidl_default_generators` 等接口生成所需的依赖，让消息能够生成并被其他包使用。

在 `sentry_sim_pkg` 中增加 `custom_command_simulator` 和 `custom_sentry_controller` 两个可执行节点，并配置对 `sentry_sim_interfaces` 的依赖：

- 模拟节点在 `/sentry/custom_request` 上发布自定义消息，使用与基础作业相同的模拟数据和发布周期。
- 控制节点订阅该话题，使用相同的校验规则和切换逻辑，向原有的 `/sentry/result` 发布结果。
- 保留基础作业节点；验收时不要同时运行基础版和自定义消息版的控制节点。

重新构建整个工作空间并加载环境后，检查接口和通信：

```bash
ros2 interface show sentry_sim_interfaces/msg/PostureRequest
ros2 topic echo /sentry/custom_request
```

运行两个新节点和原有的 `sentry_monitor`，确认一个完整数据循环的结果及统计与基础作业一致。

## 提交

提交 `sentry_sim_pkg` 的源代码、头文件、`CMakeLists.txt` 和 `package.xml`，不提交 `build/`、`install/` 和 `log/` 构建产物。完成 Bonus 2 的话，还需提交 `sentry_sim_interfaces` 的消息定义及包配置。

思考：如果控制节点启动较晚或重启，丢失之前的切换记录会对冷却判断造成什么影响？
