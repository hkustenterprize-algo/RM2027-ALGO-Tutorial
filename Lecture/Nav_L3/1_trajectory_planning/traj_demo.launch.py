"""
Nav L3 轨迹规划 RViz2 可视化例程（零编译）：
  - 启动：ros2 launch ~/tuto/Lecture/Nav_L3/1_trajectory_planning/traj_demo.launch.py
  - 看图：rviz2 -d ~/tuto/Lecture/Nav_L3/1_trajectory_planning/traj_demo.rviz
"""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

# 用 pathlib 相对本文件定位 YAML 和静态地图，避免把 /home/xxx 写死
HERE = Path(__file__).resolve().parent
YAML_PATH = str(HERE / "traj_demo.yaml")
MAP_YAML = str(HERE.parents[2] / "Homework" / "nav_hw2" / "map" / "map.yaml")


def generate_launch_description():
    return LaunchDescription([
        # ---------- 【辅助脚手架，了解即可，不用背】 ----------
        # 1a. 静态 TF（map -> odom）：因为本演示没开定位节点，用官方工具补一条恒等 TF（平移旋转默认全 0），
        #     否则 Nav2 的 Costmap 查不到 REP-105 坐标树会一直卡住等待
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            arguments=["--frame-id", "map", "--child-frame-id", "odom"],
        ),
        # 1b. RViz2 互动桥接脚本：监听 2D Goal Pose，依次调规划器、双平滑器并演示两枚开环速度对比滑块（尚未接入控制器）
        ExecuteProcess(
            cmd=["python3", str(HERE / "traj_rviz_bridge.py")],
            output="screen",
        ),

        # ---------- 【Nav2 真实功能节点（复习 Nav T2 + 本节重点）】 ----------
        # 2. Map Server（Nav T2 已学）：读取静态地图文件并发布到 /map
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",                # 节点名必须与下方 lifecycle_manager 的 node_names 一致
            output="screen",
            parameters=[{"yaml_filename": MAP_YAML}],
        ),

        # 3. Planner Server（Nav T2 已学）：生成原始锯齿 A* 路径，并维护全局代价地图
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=[YAML_PATH],
        ),

        # 4. 【本节重点】Smoother Server：提供 /smooth_path Action，挂接双平滑插件
        Node(
            package="nav2_smoother",
            executable="smoother_server",
            name="smoother_server",
            output="screen",
            parameters=[YAML_PATH],
        ),

        # 5. 【本节重点】Velocity Smoother：独立 Lifecycle 节点（非 Action Server）
        #    用 remappings 把默认输入 cmd_vel 改接到 /cmd_vel_nav，平滑输出 cmd_vel_smoothed 改接到 /cmd_vel
        Node(
            package="nav2_velocity_smoother",
            executable="velocity_smoother",
            name="velocity_smoother",
            output="screen",
            parameters=[YAML_PATH],
            remappings=[
                ("cmd_vel", "cmd_vel_nav"),           # 订阅上游发来的原始突变速度
                ("cmd_vel_smoothed", "cmd_vel"),      # 发布限加速度后的平滑速度
            ],
        ),

        # 6. Lifecycle Manager（Nav T2 已学）：按顺序把上面 4 个生命周期节点拉到 active
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_traj",
            output="screen",
            parameters=[{
                "autostart": True,            # 启动后自动 configure -> activate
                "node_names": [
                    "map_server",
                    "planner_server",
                    "smoother_server",
                    "velocity_smoother",
                ],
            }],
        ),
    ])
