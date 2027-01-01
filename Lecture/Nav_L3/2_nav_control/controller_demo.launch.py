"""
Nav L3 课堂演示（对应导航控制）：真实 Nav2 闭环控制与 RPP / MPPI 一键切换（零编译）
  - 启动（默认 RPP 纯追踪）：ros2 launch ~/tuto/Lecture/Nav_L3/2_nav_control/controller_demo.launch.py
  - 启动（切换 MPPI 预测控制）：ros2 launch ~/tuto/Lecture/Nav_L3/2_nav_control/controller_demo.launch.py controller:=MPPI
  - 看图：rviz2 -d ~/tuto/Lecture/Nav_L3/2_nav_control/controller_demo.rviz
"""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 用 pathlib 动态拼接路径，避免写死用户名
HERE = Path(__file__).resolve().parent
DEMO_YAML = str(HERE / "controller_demo.yaml")
MAP_YAML = str(HERE.parents[2] / "Homework" / "nav_hw2" / "map" / "map.yaml")


def generate_launch_description():
    # 允许启动时用 controller:=MPPI 命令行参数覆盖默认控制器（默认 RPP）
    controller_arg = DeclareLaunchArgument(
        "controller",
        default_value="RPP",
        description="选择控制器插件：RPP（Regulated Pure Pursuit）或 MPPI",
    )
    controller = LaunchConfiguration("controller")

    return LaunchDescription([
        controller_arg,

        # ---------- 【辅助脚手架，了解即可，不用背】 ----------
        # 1a. 静态 TF（map -> odom）：无真实定位节点时补一条恒等变换（平移旋转默认全 0），满足 REP-105
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            arguments=["--frame-id", "map", "--child-frame-id", "odom"],
        ),
        # 1b. 轻量运动学小车脚本：50 Hz 积分 /cmd_vel 更新位姿并广播 odom -> base_link，响应 RViz2 点目标
        ExecuteProcess(
            cmd=["python3", str(HERE / "sim_robot.py"), controller],
            output="screen",
        ),

        # ---------- 【Nav2 真实功能节点】 ----------
        # 2. Map Server（Nav T2 已学）：加载静态地图发布到 /map
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            parameters=[{"yaml_filename": MAP_YAML}],
        ),

        # 3. Planner Server（Nav T2 已学）：Theta* 全局路径规划（含 global_costmap）
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=[DEMO_YAML],
        ),

        # 4. 【本节重点】Controller Server：同时加载 RPP 与 MPPI 插件，
        #    通过 remappings 把控制器输出的原始速度改发到 /cmd_vel_nav，交给下方 velocity_smoother 限幅
        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            output="screen",
            parameters=[DEMO_YAML],
            remappings=[("cmd_vel", "cmd_vel_nav")],
        ),

        # 5. 【本节重点】Velocity Smoother：收 /cmd_vel_nav -> 施加梯形加减速限幅 -> 发 /cmd_vel 给底盘
        Node(
            package="nav2_velocity_smoother",
            executable="velocity_smoother",
            name="velocity_smoother",
            output="screen",
            parameters=[DEMO_YAML],
            remappings=[
                ("cmd_vel", "cmd_vel_nav"),
                ("cmd_vel_smoothed", "cmd_vel"),
            ],
        ),

        # 6. Lifecycle Manager：按顺序自动激活全部 4 个 Nav2 生命周期节点
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_nav_l3",
            output="screen",
            parameters=[{
                "autostart": True,
                "node_names": [
                    "map_server",
                    "planner_server",
                    "controller_server",
                    "velocity_smoother",
                ],
            }],
        ),
    ])
