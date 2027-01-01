"""
Nav L3 课堂演示（双层行为树完整闭环）：
  - 上层：sentry_bt_node（自定义 sentry_bt.xml：残血回补给 > 目标点 > 默认巡逻）
  - 下层：nav2_bt_navigator（直接复用 Nav2 官方内置行为树，串联全局规划 -> 闭环控制）

使用方式：
  - 编译并启动：
      cd ~/tuto/Lecture/Nav_L3/3_behavior_tree && colcon build --symlink-install
      source install/setup.bash && ros2 launch sentry_bt_demo sentry_bt_demo.launch.py
  - 打开 RViz2（用 2D Goal Pose 点目标）：
      rviz2 -d ~/tuto/Lecture/Nav_L3/3_behavior_tree/rviz/bt_nav_demo.rviz
  - 模拟残血抢占回补给 / 恢复满血巡逻：
      ros2 topic pub --once /low_hp std_msgs/msg/Bool "{data: true}"
      ros2 topic pub --once /low_hp std_msgs/msg/Bool "{data: false}"
"""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

# 动态拼接功能包资源路径，避免写死用户名
PKG_SHARE = Path(get_package_share_directory("sentry_bt_demo"))
DEMO_YAML = str(PKG_SHARE / "config" / "bt_nav_demo.yaml")
SENTRY_BT_XML = str(PKG_SHARE / "sentry_bt.xml")
SIM_CHASSIS = str(PKG_SHARE / "scripts" / "sim_chassis.py")

# Nav2 官方在 nav2_bt_navigator 包中已自带十余个开箱即用的内置导航行为树，
# 通常无需手写下层导航树；仅在需要选用特定内置树或替换为自定义树时覆盖 default_nav_to_pose_bt_xml。
# 这里选用官方内置的 navigate_w_replanning_only_if_goal_is_updated.xml（目标变化时规划并持续跟踪）。
NAV_BT_XML = os.path.join(
    get_package_share_directory("nav2_bt_navigator"),
    "behavior_trees",
    "navigate_w_replanning_only_if_goal_is_updated.xml",
)

# 后台 Nav2 服务器统一设为 warn 级别，过滤启动与运行时的常规 INFO 刷屏，
# 让终端清晰聚焦在上层 sentry_bt_node 的 [开始 onStart] / [中止 onHalted] / [完成 onRunning] 日志
NAV2_QUIET_ARGS = ["--ros-args", "--log-level", "warn"]

# 复用 Nav HW2 的静态测试地图
_map_candidate = Path.home() / "tuto" / "Homework" / "nav_hw2" / "map" / "map.yaml"
if not _map_candidate.exists():
    _map_candidate = Path(__file__).resolve().parents[3] / "Homework" / "nav_hw2" / "map" / "map.yaml"
MAP_YAML = str(_map_candidate)


def generate_launch_description():
    return LaunchDescription([
        # ---------- 【辅助脚手架，了解即可，不用背】 ----------
        # 1a. 静态 TF（map -> odom）：无真实定位节点时补一条恒等变换，满足 REP-105；日志写入文件不占屏
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            output="log",
            arguments=["--frame-id", "map", "--child-frame-id", "odom"],
        ),
        # 1b. 极简运动学底盘：50 Hz 积分 /cmd_vel 更新位姿并广播 odom -> base_link，发布 RViz2 轨迹与车身
        ExecuteProcess(
            cmd=["python3", SIM_CHASSIS],
            output="screen",
        ),

        # ---------- 【Nav2 下层节点（后台静默运行，仅报 WARN/ERROR）】 ----------
        # 2. Map Server（Nav T2 已学）：加载静态地图发布到 /map
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            arguments=NAV2_QUIET_ARGS,
            parameters=[{"yaml_filename": MAP_YAML}],
        ),
        # 3. Planner Server（Nav T2 已学）：A* 全局路径规划（含 global_costmap）
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            arguments=NAV2_QUIET_ARGS,
            parameters=[DEMO_YAML],
        ),
        # 4. Controller Server（Nav T3 3.1）：RPP 闭环控制，原始速度改发 /cmd_vel_nav 交给速度平滑器
        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            output="screen",
            arguments=NAV2_QUIET_ARGS,
            parameters=[DEMO_YAML],
            remappings=[("cmd_vel", "cmd_vel_nav")],
        ),
        # 5. Velocity Smoother（Nav T3 2.3）：收 /cmd_vel_nav -> 梯形加减速限幅 -> 发 /cmd_vel 给底盘
        Node(
            package="nav2_velocity_smoother",
            executable="velocity_smoother",
            name="velocity_smoother",
            output="screen",
            arguments=NAV2_QUIET_ARGS,
            parameters=[DEMO_YAML],
            remappings=[
                ("cmd_vel", "cmd_vel_nav"),
                ("cmd_vel_smoothed", "cmd_vel"),
            ],
        ),
        # 6. Behavior Server：提供 Spin / BackUp / Wait 恢复动作（切换带恢复的内置树时自动生效）
        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            output="screen",
            arguments=NAV2_QUIET_ARGS,
            parameters=[DEMO_YAML],
        ),

        # ---------- 【本节重点：下层 BT Navigator + 上层哨兵决策树】 ----------
        # 7. 下层行为树：BT Navigator（直接加载 Nav2 官方内置树 NAV_BT_XML）
        #    关键 remap：将 bt_navigator 自带的 goal_pose 订阅重映射到闲置话题，
        #    防止它直接劫持 RViz2 的 /goal_pose；所有目标必须经由上层 sentry_bt_node 仲裁后通过 /navigate_to_pose 派发
        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            parameters=[
                DEMO_YAML,
                {"default_nav_to_pose_bt_xml": NAV_BT_XML},
            ],
            remappings=[("goal_pose", "bt_navigator/goal_pose_unused")],
        ),
        # 8. Lifecycle Manager：按顺序自动激活全部 6 个 Nav2 生命周期节点
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_bt_nav",
            output="screen",
            arguments=NAV2_QUIET_ARGS,
            parameters=[{
                "autostart": True,
                "node_names": [
                    "map_server",
                    "planner_server",
                    "controller_server",
                    "velocity_smoother",
                    "behavior_server",
                    "bt_navigator",
                ],
            }],
        ),
        # 9. 【本节核心】上层哨兵决策节点：运行 sentry_bt.xml，监听 /goal_pose 与 /low_hp，通过 /navigate_to_pose 指挥 Nav2
        Node(
            package="sentry_bt_demo",
            executable="sentry_bt_node",
            name="sentry_bt_node",
            output="screen",
            parameters=[{"bt_xml": SENTRY_BT_XML}],
        ),
    ])
