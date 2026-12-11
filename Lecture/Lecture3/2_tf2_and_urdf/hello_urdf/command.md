```bash
sudo apt install joint_state_publisher_gui
```

### Without Visual

```bash
sudo apt install joint_state_publisher_gui
```

```bash
ros2 run robot_state_publisher robot_state_publisher   --ros-args -p robot_description:="$(cat hello_urdf/mini_sentry.urdf)"

ros2 run joint_state_publisher_gui joint_state_publisher_gui

rviz2
```

### With Visual

```bash
ros2 run robot_state_publisher robot_state_publisher \
  --ros-args -p robot_description:="$(cat hello_urdf/mini_sentry_visual.urdf.xacro.xml)"
```

在另外两个终端分别运行 `ros2 run joint_state_publisher_gui joint_state_publisher_gui`
和 `rviz2`。RViz2 中将 Fixed Frame 设为 `base_link`，通过 Add 添加
RobotModel，Description Topic 选择 `/robot_description`。拖动 GUI 滑块即可
控制三个关节；也可添加 TF 显示坐标系。外形是示意用的简单几何体。

```bash
ros2 run robot_state_publisher robot_state_publisher   --ros-args -p robot_description:="$(cat hello_urdf/mini_sentry.urdf)"

ros2 run joint_state_publisher_gui joint_state_publisher_gui

rviz2
```