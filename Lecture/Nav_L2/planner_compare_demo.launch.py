"""
Nav L2 演示 2（对应 7.5 路径规划）：同一代价地图上同屏对比 Dijkstra / A* / Theta*
在 minimal_nav2_demo.launch.py 基础上，仅把 planner_plugins 从 1 个扩展成 3 个真实 Nav2 插件：
  - 启动：ros2 launch ~/tuto/Lecture/Nav_L2/planner_compare_demo.launch.py
  - 看图：rviz2 -d ~/tuto/Lecture/Nav_L2/planner_compare_demo.rviz
"""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

HERE = Path(__file__).resolve().parent
GLOBAL_COSTMAP_YAML = str(HERE / "global_costmap.yaml")
MAP_YAML = str(HERE.parents[1] / "Homework" / "nav_hw2" / "map" / "map.yaml")


def generate_launch_description():
    return LaunchDescription([
        # 1. 静态 TF + 桥接脚本（传入 --compare，收到 2D Goal Pose 后依次请求 3 种规划器并分色发布）
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            arguments=["0", "0", "0", "0", "0", "0", "map", "odom"],
        ),
        ExecuteProcess(
            cmd=["python3", str(HERE / "goal_to_plan.py"), "--compare"],
            output="screen",
        ),

        # 2. Map Server
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            parameters=[{"yaml_filename": MAP_YAML}],
        ),

        # 3. Planner Server：在同一个节点里同时加载 3 个规划插件，调用 Action 时用 planner_id 指定
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=[
                GLOBAL_COSTMAP_YAML,
                {
                    "planner_plugins": ["Dijkstra", "AStar", "ThetaStar"],
                    # 插件 1：NavFn 关闭 A* 启发式 = Dijkstra
                    "Dijkstra": {
                        "plugin": "nav2_navfn_planner::NavfnPlanner",
                        "use_astar": False,
                        "allow_unknown": True,
                    },
                    # 插件 2：SmacPlanner2D（纯二维栅格 A*，关闭后平滑以直观看到格子折线）
                    "AStar": {
                        "plugin": "nav2_smac_planner::SmacPlanner2D",
                        "allow_unknown": True,
                        "smooth_path": False,
                    },
                    # 插件 3：ThetaStarPlanner（任意角度直穿空地，队内哨兵现役插件）
                    "ThetaStar": {
                        "plugin": "nav2_theta_star_planner::ThetaStarPlanner",
                        "allow_unknown": True,
                        "how_many_corners": 8,
                        "w_euc_cost": 1.0,
                        "w_traversal_cost": 2.0,
                    },
                },
            ],
        ),

        # 4. Lifecycle Manager
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_demo",
            output="screen",
            parameters=[{
                "autostart": True,
                "node_names": ["map_server", "planner_server"],
            }],
        ),
    ])
