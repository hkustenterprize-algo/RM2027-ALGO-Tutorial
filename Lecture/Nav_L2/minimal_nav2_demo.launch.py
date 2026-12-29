"""
Nav L2 演示 1（对应 7.4.4 Costmap2D）：最小可运行 Nav2（直接复用 global_costmap.yaml，零编译）
启动 3 个真实 Nav2 节点（map_server + planner_server + lifecycle_manager）+ RViz2 点选桥接脚本
  - 启动：ros2 launch ~/tuto/Lecture/Nav_L2/minimal_nav2_demo.launch.py
  - 看图：rviz2 -d ~/tuto/Lecture/Nav_L2/minimal_nav2_demo.rviz
  - 前置：sudo apt install ros-jazzy-navigation2
"""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

# 用 Python pathlib 动态拼路径，避免把 /home/xxx 写死
# Path(__file__).resolve().parent = 本 launch 文件所在的目录（即 Lecture/Nav_L2/）
HERE = Path(__file__).resolve().parent
GLOBAL_COSTMAP_YAML = str(HERE / "global_costmap.yaml")
# HERE.parents[1] 往上退两级到 tuto/ 根目录，再拼出静态地图文件路径
MAP_YAML = str(HERE.parents[1] / "Homework" / "nav_hw2" / "map" / "map.yaml")


# ROS 2 Python launch 文件的固定入口函数，返回的列表里每一项都会被启动
def generate_launch_description():
    return LaunchDescription([
        # 1. 静态 TF（map -> odom）+ RViz2 互动桥接脚本（广播可点选的 odom -> base_link，并转发 2D Goal Pose）
        #    arguments 顺序：[x, y, z, yaw, pitch, roll, 父坐标系, 子坐标系]
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            arguments=["0", "0", "0", "0", "0", "0", "map", "odom"],
        ),
        # 用 ExecuteProcess 直接运行同目录的 Python 桥接脚本（无需 colcon 编译）：
        # 在 RViz2 点 "2D Pose Estimate" 可移动小车起点，点 "2D Goal Pose" 自动调用规划器画绿线
        ExecuteProcess(
            cmd=["python3", str(HERE / "goal_to_plan.py")],
            output="screen",
        ),

        # 2. Map Server：读取静态地图（map.yaml + map.pgm）并发布到 /map 话题
        Node(
            package="nav2_map_server",      # ROS 2 功能包名
            executable="map_server",        # 包里的可执行程序名
            name="map_server",              # 运行时节点名（必须与下面 node_names 一字不差）
            output="screen",                # 把该节点日志直接打印到当前终端，方便排错
            # parameters 列表既可以直接传 Python 字典，也可以传 YAML 文件路径
            parameters=[{"yaml_filename": MAP_YAML}],
        ),

        # 3. Planner Server：内置 Global Costmap，并提供 /compute_path_to_pose 规划 Action
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",          # 节点名同样要与下面 node_names 一字不差
            output="screen",
            parameters=[
                # (a) 直接传入本目录的 global_costmap.yaml，配置内置的全局代价地图
                GLOBAL_COSTMAP_YAML,
                # (b) 用字典补充配置规划器插件（对应 7.3 的可插拔插件机制）
                {
                    "planner_plugins": ["GridBased"],   # 声明一个名为 GridBased 的规划插件
                    "GridBased": {
                        "plugin": "nav2_navfn_planner::NavfnPlanner",  # 指定使用 NavFn 规划器
                        "use_astar": True,              # True = 用 A* 搜索；False = 用 Dijkstra
                    },
                },
            ],
        ),

        # 4. Lifecycle Manager：Nav2 启停管家，负责按顺序把上面两个 Lifecycle 节点拉到 active
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_demo",
            output="screen",
            parameters=[{
                # autostart=True：启动后自动按顺序 configure -> activate；
                # 若设为 False（默认值），节点会一直停在 unconfigured 干坐着不动
                "autostart": True,
                # node_names：按列表先后顺序逐个激活（先等地图就绪，再开规划器）；
                # 这里的名字必须与上面 Node(..., name="...") 一字不差，拼错一个字母就会卡死
                "node_names": ["map_server", "planner_server"],
            }],
        ),
    ])
