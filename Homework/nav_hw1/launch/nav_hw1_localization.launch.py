from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    rviz_enabled = LaunchConfiguration("rviz")
    package_share = FindPackageShare("nav_hw1_localization")
    map_file = PathJoinSubstitution([package_share, "map", "map.pgm"])
    config_file = PathJoinSubstitution([package_share, "config", "nav_hw1.yaml"])
    rviz_config = PathJoinSubstitution(
        [package_share, "rviz", "nav_hw1_localization.rviz"]
    )

    common_parameters = {
        "map_file": map_file,
        "resolution": 0.05,
        "origin_x": -7.5,
        "origin_y": -0.5,
        "wall_height": 5.0,
        "wall_sample_step": 0.2,
        "sensor_height": 0.3,
        "map_frame": "map",
        "odom_frame": "odom",
        "base_frame": "base_link",
        # 机器人从底部走廊中的一个空闲栅格出发，
        # GICP 也从同一个初始猜测开始。
        "initial_pose": [0.0, 0.0, 0.0],
    }

    simulation_node = Node(
        package="nav_hw1_localization",
        executable="simulation_node",
        name="simulation_node",
        output="screen",
        parameters=[config_file, common_parameters],
    )

    localization_node = Node(
        package="nav_hw1_localization",
        executable="localization_node",
        name="localization_node",
        output="screen",
        parameters=[config_file, common_parameters],
        prefix=['gdb -ex run -ex "thread apply all bt" --batch --args'],
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        condition=IfCondition(rviz_enabled),
    )

    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        simulation_node,
        localization_node,
        rviz_node,
    ])
