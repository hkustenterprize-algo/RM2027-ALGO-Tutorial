# 小作业2：话题计数器

## 目标

练习 C++ 类、头文件与源文件分离，以及 ROS 2 话题的发布和订阅

## 任务

创建一个名为 `counter_pkg` 的 ROS 2 C++ 包，包含两个独立的节点：

1. **发布者 `counter_publisher`**
   - 每秒向 `/counter` 话题发布一个 `std_msgs::msg::Int32` 消息
   - 从 `0` 开始，每次发布后计数加 `1`
   - 在终端打印本次发布的数字
2. **订阅者 `counter_subscriber`**
   - 订阅 `/counter` 话题，收到消息后打印数字及其奇偶性
   - 例如收到 `3` 时输出 `Received: 3 (odd)`，收到 `4` 时输出 `Received: 4 (even)`

两个节点分别用类实现，将类的声明放在 `.hpp` 中，定义放在 `.cpp` 中，参考本讲的 `hello_pkg`
在关键代码处添加简短注释，说明发布者、定时器和订阅回调的作用

## 创建与构建

以本目录作为 ROS 2 工作空间：

```bash
source /opt/ros/jazzy/setup.bash
cd ~/tuto/hw2
mkdir -p src
cd src
ros2 pkg create counter_pkg --build-type ament_cmake --dependencies rclcpp std_msgs
cd ..
colcon build --packages-select counter_pkg
source install/setup.bash
```

创建包后，需要自行编写节点，并修改 `CMakeLists.txt`，使两个可执行文件都能构建和安装
每次修改代码后重新运行 `colcon build`；在新的终端运行前，先加载 ROS 2 环境和本工作空间的 `install/setup.bash`

## 验收

分别在两个已加载环境的终端运行：

```bash
ros2 run counter_pkg counter_publisher
```

```bash
ros2 run counter_pkg counter_subscriber
```

确认发布者每秒输出递增的数字，订阅者能持续收到相同数字并正确判断奇偶性
订阅者启动较晚时，从当前收到的数字开始即可，不要求收到启动前的消息

## Bonus 1：组件化节点

在保留基础作业两个可执行节点的同时，将发布者和订阅者各实现为一个组件，放在 `counter_pkg` 中：

- 组件类分别命名为 `hw2::CounterPublisherComponent` 和 `hw2::CounterSubscriberComponent`
- 构造函数接收 `const rclcpp::NodeOptions &`，并传给 `rclcpp::Node`
- 组件使用与基础作业相同的 `/counter` 话题和 `std_msgs::msg::Int32` 消息类型，功能保持一致
- 在源文件中使用 `RCLCPP_COMPONENTS_REGISTER_NODE` 注册组件，不为组件编写 `main`
- 在 `package.xml` 和 `CMakeLists.txt` 中配置 `rclcpp_components` 依赖，将组件编译为共享库、注册并安装

`RCLCPP_COMPONENTS_REGISTER_NODE` 的作用是注册组件类，并不会直接启动节点；需要由组件容器加载
构建后在一个终端启动容器：

```bash
ros2 run rclcpp_components component_container
```

在另一个已加载环境的终端中加载组件并检查：

```bash
ros2 component load /ComponentManager counter_pkg hw2::CounterPublisherComponent
ros2 component load /ComponentManager counter_pkg hw2::CounterSubscriberComponent
ros2 component list
```

确认容器中同时运行两个组件，订阅组件能收到计数消息
验收时不要同时运行基础作业的发布者，以免话题上有多个发布者

## Bonus 2：自定义消息

创建一个独立的接口包 `counter_interfaces`，在其中定义 `msg/Counter.msg`：

```text
int32 value
bool is_even
```

- 配置 `rosidl_default_generators` 等接口生成所需的依赖，让消息能够生成并被其他包使用
- 在 `counter_pkg` 中增加两个可执行节点 `custom_counter_publisher` 和 `custom_counter_subscriber`，并配置对 `counter_interfaces` 的依赖
- 发布者每秒向 `/custom_counter` 发布递增的计数值，以及对应的偶数标记
- 订阅者收到后打印计数值和奇偶性，确保与发布的标记一致
- 保留基础作业使用的 `std_msgs::msg::Int32` 节点

重新构建整个工作空间并加载环境后，可以用下面的命令检查接口和通信：

```bash
ros2 interface show counter_interfaces/msg/Counter
ros2 topic echo /custom_counter
```

分别启动两个新节点，确认消息中的 `value` 递增，`is_even` 在偶数时为 `true`、奇数时为 `false`

## 提交

提交 `counter_pkg` 的源代码、头文件、`CMakeLists.txt` 和 `package.xml`，不提交 `build/`、`install/` 和 `log/` 构建产物

完成 Bonus 2 的话，还需提交 `counter_interfaces` 的消息定义及包配置

思考：如果只关心最新的计数值，话题队列长度设为 `1` 有什么意义？
