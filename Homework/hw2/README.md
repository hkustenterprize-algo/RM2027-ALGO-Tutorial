# 小作业 2：哨兵姿态通信与监控

## 目标

在 [小作业 1](../hw1/README.md) 中，我们在单个 C++ 程序里完成了哨兵姿态切换的本地模拟。到了真实机器人上，**指令下发**、**姿态控制**与**状态监控**通常是彼此独立的模块，需要通过 ROS 2 话题实时通信，通过参数文件灵活配置参数，并用 `launch` 文件一键拉起。

延续小作业 1 的场景，本作业将哨兵姿态模拟器拆分为一个 ROS 2 C++ 功能包 `sentry_sim_pkg`，通过模拟输入完成多节点协作、参数配置与一键启动。

---

## 推荐目录结构

以本目录 `Homework/hw2/` 作为 ROS 2 工作空间，完成后目录结构建议如下（参考 `Lecture/Lecture2/2_hello_ros2/src/hello_pkg`）：

```text
Homework/hw2/
└── src/
    └── sentry_sim_pkg/
        ├── config/
        │   └── params.yaml
        ├── launch/
        │   └── sentry_sim.launch.py
        ├── include/
        │   └── sentry_sim_pkg/
        │       ├── command_simulator.hpp
        │       ├── sentry_controller.hpp
        │       └── sentry_monitor.hpp
        ├── src/
        │   ├── command_simulator.cpp
        │   ├── sentry_controller.cpp
        │   └── sentry_monitor.cpp
        ├── CMakeLists.txt
        └── package.xml
```

> 若你将小作业 1 中的 `Sentry` 状态机逻辑抽成单独的头文件/源文件，也可根据需要改变该文件结构。

---

## 任务要求

创建一个名为 `sentry_sim_pkg` 的 ROS 2 C++ 包，实现三个独立节点，话题拓扑如下：

```text
command_simulator  -- /sentry/request -->  sentry_controller  -- /sentry/result -->  sentry_monitor
```

三个节点分别用 OOP 类实现（继承 `rclcpp::Node`，声明放 `.hpp`，定义放 `.cpp`，使用RM2027命名空间）。三个节点的发布者和订阅者均使用队列长度 `10`。

可参考如下公共枚举定义：

```cpp
namespace RM2027 {
enum class Posture : int32_t { MOVE = 0, ATTACK = 1, DEFENSE = 2 };
enum class SwitchResult { ACCEPTED, REJECTED_COOLDOWN, REJECTED_SAME_MODE };
}  // namespace RM2027
```

### 1. 指令模拟节点 `command_simulator`

- 节点名设为 `command_simulator`（`Node("command_simulator")`，以便与 `params.yaml` 对应）。
- 使用定时器按固定周期向 `/sentry/request` 发布请求，消息类型为 `std_msgs::msg::Int32MultiArray`。
- 通过 ROS 2 参数 `publish_period_ms` 配置发布周期（默认 `2000`，单位毫秒）。
- 约定 `data` 恰好包含两个整数：`[模拟时间（秒）, 目标姿态编号]`，其中目标姿态编号 `0 = MOVE`、`1 = ATTACK`、`2 = DEFENSE`。
- 按顺序循环发布下表中的 6 条数据。每循环一次，**所有模拟时间加 20 秒**（第二轮为 `20、23、25、29、30、35`，以此类推）。模拟时间不代表消息实际发送间隔。
- 每次发布时用 `RCLCPP_INFO` 打印模拟时间和目标姿态。

| 第一轮模拟时间（秒） | 请求姿态 | 预期结果 | 处理后姿态 |
|---:|---|---|---|
| 0 | `ATTACK` | `ACCEPTED` | `ATTACK` |
| 3 | `DEFENSE` | `REJECTED_COOLDOWN` | `ATTACK` |
| 5 | `DEFENSE` | `ACCEPTED` | `DEFENSE` |
| 9 | `MOVE` | `REJECTED_COOLDOWN` | `DEFENSE` |
| 10 | `MOVE` | `ACCEPTED` | `MOVE` |
| 15 | `DEFENSE` | `ACCEPTED` | `DEFENSE` |

> **实现提示**：
> - 头文件：`#include "std_msgs/msg/int32_multi_array.hpp"`
> - `std_msgs::msg::Int32MultiArray` 的 `data` 字段是 `std::vector<int32_t>`，可直接写 `msg.data = {sim_time, posture};`。
> - 建议用成员变量记录当前发到第几条（`0 ~ 5`）以及累计时间偏移（`round_offset_sec`），每发完第 6 条后索引归零、偏移 `+= 20`。

### 2. 姿态控制节点 `sentry_controller`

- 节点名设为 `sentry_controller`（`Node("sentry_controller")`）。
- 订阅 `/sentry/request`，维护当前姿态（初始为 `MOVE`）、上次成功切换的模拟时间和上一条有效请求的模拟时间。
- 通过 ROS 2 参数 `cooldown_sec` 配置冷却时间（默认 `5`，单位秒）。
- 切换规则延续小作业 1：
  - 第一次成功切换不受冷却限制；之后两次**成功**切换之间至少间隔 `cooldown_sec` 秒（恰好相等时允许切换）。
  - 请求当前已有姿态时判定为无需切换（`REJECTED_SAME_MODE`）；仍在冷却中则拒绝切换（`REJECTED_COOLDOWN`）。两种情况下都不改变当前姿态或上次成功切换时间。
  - 请求必须恰好包含两个整数（`msg->data.size() == 2`），模拟时间非负且不早于上一条有效请求，姿态编号为 `0`、`1` 或 `2`。无效请求应使用 `RCLCPP_WARN` 打印警告，**不发布结果**，也不改变任何内部状态。
- 对每条有效请求向 `/sentry/result` 发布一条 `std_msgs::msg::String`，格式如下（姿态字段始终表示处理后的当前姿态）：

  ```text
  ACCEPTED ATTACK
  REJECTED_COOLDOWN ATTACK
  REJECTED_SAME_MODE MOVE
  ```

  每次处理请求时打印模拟时间、目标姿态和结果。本作业不要求计算姿态效果摘要、强化姿态或累计时间衰减。

> **实现提示**：
> - 可用 `bool has_switched_ = false;` 区分“是否发生过第一次成功切换”，用 `bool has_valid_request_ = false;` 区分“是否收到过有效请求”（避免第 1 条 `time = 0` 的合法请求被误判）。
> - 注意检查顺序：先校验输入合法性（长度、时间非负且单调不减、姿态编号合法）→ 再更新“上一条有效请求时间”→ 再判断“是否同姿态”→ 最后判断“是否在冷却中”。

### 3. 监控节点 `sentry_monitor`

- 节点名设为 `sentry_monitor`（`Node("sentry_monitor")`）。
- 订阅 `/sentry/result`，打印每条可识别的结果。
- 每收到 6 条可识别的结果，打印这一批的成功与拒绝次数，然后将本批计数清零。`ACCEPTED` 计为成功，`REJECTED_COOLDOWN` 和 `REJECTED_SAME_MODE` 计为拒绝。
- 仅接受上述三种结果类型和 `MOVE`、`ATTACK`、`DEFENSE` 三种姿态组成的消息；格式或内容不认识时使用 `RCLCPP_WARN` 打印警告，不计入本批。

> **实现提示**：
> - 解析 `msg->data` 时可用 `std::istringstream iss(msg->data);` 依次读出 `result_str` 和 `posture_str`，同时检查后面没有多余字段（例如 `!(iss >> extra)`），避免把多余字符的非法消息误判为合法。

### 4. 参数文件与一键启动（`config` 与 `launch`）

参考 `Lecture/Lecture2/2_hello_ros2/src/hello_pkg` 的 `config/params.yaml` 和 `launch/hello.launch.py`：

- 在 `config/params.yaml` 中为 `command_simulator` 配置 `publish_period_ms`（如 `2000`），为 `sentry_controller` 配置 `cooldown_sec`（如 `5`）。YAML 层级格式参考如下（注意顶层 `/节点名:` 与 `ros__parameters:` 必须严格一致）：

  ```yaml
  /command_simulator:
    ros__parameters:
      publish_period_ms: 2000

  /sentry_controller:
    ros__parameters:
      cooldown_sec: 5
  ```

- 在 `launch/sentry_sim.launch.py` 中一键启动 `sentry_monitor`、`sentry_controller` 和 `command_simulator` 三个节点，并为 `command_simulator` 与 `sentry_controller` 加载 `config/params.yaml`。
- 在 `package.xml` 中添加运行时依赖：

  ```xml
  <exec_depend>launch</exec_depend>
  <exec_depend>launch_ros</exec_depend>
  ```

- 在 `CMakeLists.txt` 中正确安装三个可执行文件以及 `launch`、`config` 目录（标准 `ament_cmake` 或 `ament_cmake_auto` 写法均可，参考 `hello_pkg/CMakeLists.txt`；若用 `ament_cmake_auto`，记得把 `package.xml` 里的 `<buildtool_depend>` 改为 `ament_cmake_auto`，末尾使用 `ament_auto_package(INSTALL_TO_SHARE launch config)`）。

---

## 推荐开发步骤（边写边测）

不建议一口气写完所有文件再一起排错，推荐按以下顺序逐步验证：

1. **建包并跑通空构建**：先按下一节命令创建 `sentry_sim_pkg` 并 `colcon build` 一次，确认工作空间环境正常。
2. **先写 `command_simulator`**：单独运行 `ros2 run sentry_sim_pkg command_simulator`，另开终端用 `ros2 topic echo /sentry/request` 和 `ros2 topic hz /sentry/request` 确认数据内容、2 秒周期和每轮 +20 秒逻辑无误。
3. **再写 `sentry_controller`**：先用下方“手动发消息验收”测完正常切换、冷却拒绝、同姿态拒绝和非法输入，再连上 `command_simulator` 观察 `ros2 topic echo /sentry/result`。
4. **再写 `sentry_monitor`**：三个终端分别跑三个节点，确认每满 6 条打印一次 `成功 4 / 拒绝 2`。
5. **最后补 `config/params.yaml` 与 `launch/sentry_sim.launch.py`**：使用 `colcon build --symlink-install` 构建后一键拉起，并试改 `params.yaml` 验证无需重编即可生效。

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
colcon build --symlink-install --packages-select sentry_sim_pkg
source install/setup.bash
```

> **构建与环境提醒**：
> - `colcon build` **必须在工作空间根目录 `Homework/hw2/` 下执行**，不要在 `src/` 内执行。
> - 加上 `--symlink-install` 后，修改 `config/params.yaml` 或 `launch/sentry_sim.launch.py` **无需重新编译**，重启 `ros2 launch` 即可生效（修改 `.cpp` / `.hpp` / `CMakeLists.txt` 仍需重新 `colcon build`）。
> - 每新开一个终端运行或调试前，都需要先 `source /opt/ros/jazzy/setup.bash` 和 `source install/setup.bash`。

---

## 验收

### 1. 一键启动验收

```bash
ros2 launch sentry_sim_pkg sentry_sim.launch.py
```

- [ ] 三个节点均正常启动（可在另一终端用 `ros2 node list` 确认三个节点名）。
- [ ] 能正确读取 `config/params.yaml` 中的参数：可用 `ros2 param get /command_simulator publish_period_ms` 与 `ros2 param get /sentry_controller cooldown_sec` 检查；并将 `publish_period_ms` 改为 `1000`，重启 `launch` 观察发布频率变快一倍（若构建时未加 `--symlink-install`，需先重新 `colcon build`）。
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
- [ ] （自查补充）可再测试 `{data: [5, 2]}`（同姿态，应返回 `REJECTED_SAME_MODE DEFENSE`）和 `{data: [4, 0]}`（时间倒退，应打印警告且不发布结果）。

---

## 常用调试命令 & 常见踩坑排查

### 常用调试命令

```bash
ros2 node list                                          # 查看当前运行的节点
ros2 topic list                                         # 查看当前活跃话题
ros2 topic echo /sentry/request                         # 实时查看请求数据
ros2 topic echo /sentry/result                          # 实时查看控制结果
ros2 topic hz /sentry/request                           # 检查发布频率是否符合 publish_period_ms
ros2 param list /command_simulator                      # 列出节点参数
ros2 param get /command_simulator publish_period_ms     # 检查参数是否从 YAML 成功加载
```

### 常见踩坑

| 现象 | 常见原因 | 解决方法 |
|---|---|---|
| `Package 'sentry_sim_pkg' not found` | 新终端忘了加载工作空间环境 | 在 `Homework/hw2/` 执行 `source install/setup.bash` |
| `file 'sentry_sim.launch.py' was not found` | `CMakeLists.txt` 没安装 `launch` 目录 | 添加 `install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})`（或 `INSTALL_TO_SHARE launch config`）并重新构建 |
| 改了 `params.yaml` 但节点还是用默认值 | ① YAML 里的 `/节点名:` 与代码 `Node("...")` 不一致，或 `ros__parameters:` 拼写/缩进错了；② 没加 `--symlink-install` 且没重编 | 用 `ros2 param get` 核对参数值；检查节点名、两个下划线和 2 空格缩进；重新 `colcon build --symlink-install` |
| 启动后第一轮少收了第 1 条消息 | 三个节点并发启动，发布者在订阅者连上之前就发了第一条 | 正常现象，观察下一批完整 6 条即可；也可在 launch 里把 `monitor` 和 `controller` 排在 `simulator` 前面 |
| `src/` 目录下多出了 `build/` `install/` `log/` | 在 `src/` 里误敲了 `colcon build` | 删掉 `src/` 里的这三个目录，退回 `Homework/hw2/` 再执行 `colcon build` |

---

## Bonus 1（选做）：组件化节点

> 参考文档：ROS 2 Jazzy 官方教程 [Composing multiple nodes in a single process](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Composition.html)（概念补充：[About Composition](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Composition.html)）。

在保留三个独立可执行节点的同时，将模拟节点和控制节点各实现为一个组件，放在 `sentry_sim_pkg` 中：

- 组件类分别命名为 `RM2027::CommandSimulatorComponent` 和 `RM2027::SentryControllerComponent`，功能、话题、参数及消息类型与基础作业一致。
- 构造函数接收 `const rclcpp::NodeOptions &`，并传给 `rclcpp::Node`。
- 在源文件中使用 `RCLCPP_COMPONENTS_REGISTER_NODE` 注册组件，不为组件编写 `main`。
- 在 `package.xml` 和 `CMakeLists.txt` 中配置 `rclcpp_components` 依赖，将组件编译为共享库（`SHARED`）、通过 `rclcpp_components_register_nodes` 注册并安装。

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

> 参考文档：ROS 2 Jazzy 官方教程 [Creating custom msg and srv files](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Custom-ROS2-Interfaces.html)。

创建独立的接口包 `sentry_sim_interfaces`（`ros2 pkg create sentry_sim_interfaces --build-type ament_cmake`），在其中定义 `msg/PostureRequest.msg`：

```text
int32 time_sec
int32 posture
```

配置 `rosidl_default_generators` 等接口生成依赖（`package.xml` 需包含 `<member_of_group>rosidl_interface_packages</member_of_group>`），并在 `sentry_sim_pkg` 中增加 `custom_command_simulator` 和 `custom_sentry_controller` 两个可执行节点：

- 模拟节点向 `/sentry/custom_request` 发布自定义消息，使用与基础作业相同的模拟数据和发布周期。
- 控制节点订阅该话题，沿用相同的校验与切换逻辑，向原有的 `/sentry/result` 发布结果。
- 保留基础作业节点；验收时不要同时运行基础版和自定义消息版的控制节点。

重新构建（注意先编或一起编 `sentry_sim_interfaces`，不要只 `--packages-select sentry_sim_pkg`）并加载环境后检查接口和通信：

```bash
colcon build --symlink-install
source install/setup.bash
ros2 interface show sentry_sim_interfaces/msg/PostureRequest
ros2 topic echo /sentry/custom_request
```

运行两个新节点和原有的 `sentry_monitor`，确认结果及统计与基础作业一致。

---

## 提交

提交 `sentry_sim_pkg` 的源代码、头文件、`config/`、`launch/`、`CMakeLists.txt` 和 `package.xml`，**不要**提交 `build/`、`install/` 和 `log/` 构建产物。完成 Bonus 2 的话，还需提交 `sentry_sim_interfaces` 的消息定义及包配置。

> **思考**：如果控制节点启动较晚或中途重启，丢失之前的切换记录会对冷却判断造成什么影响？
