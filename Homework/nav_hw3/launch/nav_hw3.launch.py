from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("nav_hw3_mpc_controller")
    config_file = PathJoinSubstitution([package_share, "config", "nav_hw3.yaml"])
    rviz_config = PathJoinSubstitution([package_share, "rviz", "nav_hw3.rviz"])
    rviz_enabled = LaunchConfiguration("rviz")

    simulation_node = Node(
        package="nav_hw3_mpc_controller",
        executable="simulation_node",
        name="simulation_node",
        output="screen",
        parameters=[config_file],
    )

    # 本作业中 Controller Server 是唯一的 Nav2 服务器。仿真器把随机路径
    # 直接发给它的 FollowPath action。
    controller_server = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        output="screen",
        parameters=[config_file],
    )

    lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager",
        output="screen",
        parameters=[
            {
                "autostart": True,
                "node_names": ["controller_server"],
            }
        ],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        condition=IfCondition(rviz_enabled),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
                description="Start RViz2 with the supplied layout",
            ),
            simulation_node,
            controller_server,
            lifecycle_manager,
            rviz_node,
        ]
    )
