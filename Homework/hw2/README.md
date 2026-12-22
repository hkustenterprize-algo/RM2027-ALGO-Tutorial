# 小作业 2：哨兵姿态通信与监控

## 目标

在 [小作业 1](../hw1/README.md) 中，我们在单个 C++ 程序里完成了哨兵姿态切换的本地模拟。到了真实机器人上，**指令下发**、**姿态控制**与**状态监控**通常是彼此独立的模块，需要通过 ROS 2 话题实时通信，通过参数文件灵活配置参数，并用 `launch` 文件一键拉起。

延续小作业 1 的场景，本作业将哨兵姿态模拟器拆分为一个 ROS 2 C++ 功能包 `sentry_sim_pkg`，通过模拟输入完成多节点协作、参数配置与一键启动。

---

## 任务要求

创建一个名为 `sentry_sim_pkg` 的 ROS 2 C++ 包，实现三个独立节点，话题拓扑如下：

```text
command_simulator  -- /sentry/request -->  sentry_controller  -- /sentry/result -->  sentry_monitor
```

建议将小作业 1 中的 `Sentry` 姿态切换逻辑拆分整理到 `include/sentry_sim_pkg/` 与 `src/` 中，三个节点分别用类实现（声明放 `.hpp`，定义放 `.cpp`，可放在 `RM2027` 命名空间内），参考 `Lecture/Lecture2/2_hello_ros2/src/hello_pkg`。三个节点的发布者和订阅者均使用队列长度 `10`。

### 1. 指令模拟节点 `command_simulator`

- 使用定时器按固定周期向 `/sentry/request` 发布请求，消息类型为 `std_msgs::msg::Int32MultiArray`。
- 通过 ROS 2 参数 `publish_period_ms` 配置发布周期（默认 `2000`，单位毫秒）。
- 约定 `data` 恰好包含两个整数：`[模拟时间（秒）, 目标姿态编号]`，其中 `0 = MOVE`、`1 = ATTACK`、`2 = DEFENSE`。
- 按顺序循环发布下表中的 6 条数据。每循环一次，**所有模拟时间加 20 秒**（第二轮为 `20、23、25、29、30、35`，以此类推）。模拟时间不代表消息实际发送间隔。
- 每次发布时打印模拟时间和目标姿态。

| 第一轮模拟时间（秒） | 请求姿态 | 预期结果 | 处理后姿态 |
|---:|---|---|---|
| 0 | `ATTACK` | `ACCEPTED` | `ATTACK` |
| 3 | `DEFENSE` | `REJECTED_COOLDOWN` | `ATTACK` |
| 5 | `DEFENSE` | `ACCEPTED` | `DEFENSE` |
| 9 | `MOVE` | `REJECTED_COOLDOWN` | `DEFENSE` |
| 10 | `MOVE` | `ACCEPTED` | `MOVE` |
| 15 | `DEFENSE` | `ACCEPTED` | `DEFENSE` |

### 2. 姿态控制节点 `sentry_controller`

- 订阅 `/sentry/request`，维护当前姿态（初始为 `MOVE`）、上次成功切换的模拟时间和上一条有效请求的模拟时间。
- 通过 ROS 2 参数 `cooldown_sec` 配置冷却时间（默认 `5`，单位秒）。
- 切换规则延续小作业 1：
  - 第一次成功切换不受冷却限制；之后两次**成功**切换之间至少间隔 `cooldown_sec` 秒（恰好相等时允许切换）。
  - 请求当前已有姿态时判定为无需切换；仍在冷却中则拒绝切换。两种情况下都不改变当前姿态或上次成功切换时间。
  - 请求必须恰好包含两个整数，模拟时间非负且不早于上一条有效请求，姿态编号为 `0`、`1` 或 `2`。无效请求应打印警告，**不发布结果**，也不改变任何内部状态。
- 对每条有效请求向 `/sentry/result` 发布一条 `std_msgs::msg::String`，格式如下（姿态字段始终表示处理后的当前姿态）：

  ```text
  ACCEPTED ATTACK
  REJECTED_COOLDOWN ATTACK
  REJECTED_SAME_MODE MOVE
  ```

  每次处理请求时打印模拟时间、目标姿态和结果。本作业不要求计算姿态效果摘要、强化姿态或累计时间衰减。

### 3. 监控节点 `sentry_monitor`

- 订阅 `/sentry/result`，打印每条可识别的结果。
- 每收到 6 条可识别的结果，打印这一批的成功与拒绝次数，然后将本批计数清零。`ACCEPTED` 计为成功，`REJECTED_COOLDOWN` 和 `REJECTED_SAME_MODE` 计为拒绝。
- 仅接受上述三种结果类型和 `MOVE`、`ATTACK`、`DEFENSE` 三种姿态组成的消息；格式或内容不认识时打印警告，不计入本批。

### 4. 参数文件与一键启动（`config` 与 `launch`）

参考 `hello_pkg` 的 `config/params.yaml` 和 `launch/hello.launch.py`：

- 在 `config/params.yaml` 中为 `command_simulator` 配置 `publish_period_ms`（如 `2000`），为 `sentry_controller` 配置 `cooldown_sec`（如 `5`）。
- 在 `launch/sentry_sim.launch.py` 中一键启动 `sentry_monitor`、`sentry_controller` 和 `command_simulator` 三个节点，并加载 `config/params.yaml`。
- 在 `CMakeLists.txt` 中正确安装三个可执行文件以及 `launch`、`config` 目录。

---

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

每次修改代码、参数文件或 `launch` 文件后重新运行 `colcon build`；在新的终端运行前，先加载 ROS 2 环境和本工作空间的 `install/setup.bash`。

---

## 验收

### 1. 一键启动验收

```bash
ros2 launch sentry_sim_pkg sentry_sim.launch.py
```

- [ ] 三个节点均正常启动，且能正确读取 `config/params.yaml` 中的参数（可尝试将 `publish_period_ms` 改为 `1000` 后重新构建，观察发布频率变化）。
- [ ] 从第一轮开始观察，6 条请求结果与上表完全一致；连续运行到第二轮，模拟时间递增 20 秒且成功与拒绝顺序不变。
- [ ] 监控节点每收到完整的连续 6 条结果，输出成功 `4` 次、拒绝 `2` 次（若启动瞬间丢了首条消息，可观察下一批完整连续 6 条）。

### 2. 单独启动与手动发消息验收

停止 `launch`，在一个终端单独启动控制节点以重置状态：

```bash
ros2 run sentry_sim_pkg sentry_controller
```

在另一个已加载环境的终端手动发布（也可另开终端 `ros2 topic echo /sentry/result` 观察）：

```bash
ros2 topic pub --once /sentry/request std_msgs/msg/Int32MultiArray "{data: [0, 1]}"
ros2 topic pub --once /sentry/request std_msgs/msg/Int32MultiArray "{data: [3, 2]}"
ros2 topic pub --once /sentry/request std_msgs/msg/Int32MultiArray "{data: [5, 2]}"
ros2 topic pub --once /sentry/request std_msgs/msg/Int32MultiArray "{data: [6, 9]}"
```

- [ ] 前三条依次发布 `ACCEPTED ATTACK`、`REJECTED_COOLDOWN ATTACK`、`ACCEPTED DEFENSE`。
- [ ] 第四条无效请求 `{data: [6, 9]}` 打印警告且不发布结果。

---

## Bonus 1（选做）：组件化节点

在保留三个独立可执行节点的同时，将模拟节点和控制节点各实现为一个组件，放在 `sentry_sim_pkg` 中：

- 组件类分别命名为 `RM2027::CommandSimulatorComponent` 和 `RM2027::SentryControllerComponent`，功能、话题、参数及消息类型与基础作业一致。
- 构造函数接收 `const rclcpp::NodeOptions &`，并传给 `rclcpp::Node`。
- 在源文件中使用 `RCLCPP_COMPONENTS_REGISTER_NODE` 注册组件，不为组件编写 `main`。
- 在 `package.xml` 和 `CMakeLists.txt` 中配置 `rclcpp_components` 依赖，将组件编译为共享库、注册并安装。

构建后在一个终端启动组件容器：

```bash
ros2 run rclcpp_components component_container
```

在另一个终端加载组件并检查：

```bash
ros2 component load /ComponentManager sentry_sim_pkg RM2027::SentryControllerComponent
ros2 component load /ComponentManager sentry_sim_pkg RM2027::CommandSimulatorComponent
ros2 component list
```

再运行基础作业的 `sentry_monitor`，确认能收到组件产生的结果（验收时不要同时运行基础版的模拟节点或控制节点，以免重复发布）。

## Bonus 2（选做）：自定义请求消息

创建独立的接口包 `sentry_sim_interfaces`，在其中定义 `msg/PostureRequest.msg`：

```text
int32 time_sec
int32 posture
```

配置 `rosidl_default_generators` 等接口生成依赖，并在 `sentry_sim_pkg` 中增加 `custom_command_simulator` 和 `custom_sentry_controller` 两个可执行节点：

- 模拟节点向 `/sentry/custom_request` 发布自定义消息，使用与基础作业相同的模拟数据和发布周期。
- 控制节点订阅该话题，沿用相同的校验与切换逻辑，向原有的 `/sentry/result` 发布结果。
- 保留基础作业节点；验收时不要同时运行基础版和自定义消息版的控制节点。

重新构建并加载环境后检查接口和通信：

```bash
ros2 interface show sentry_sim_interfaces/msg/PostureRequest
ros2 topic echo /sentry/custom_request
```

运行两个新节点和原有的 `sentry_monitor`，确认结果及统计与基础作业一致。

---

## 提交

提交 `sentry_sim_pkg` 的源代码、头文件、`config/`、`launch/`、`CMakeLists.txt` 和 `package.xml`，**不要**提交 `build/`、`install/` 和 `log/` 构建产物。完成 Bonus 2 的话，还需提交 `sentry_sim_interfaces` 的消息定义及包配置。

> **思考**：如果控制节点启动较晚或中途重启，丢失之前的切换记录会对冷却判断造成什么影响？
