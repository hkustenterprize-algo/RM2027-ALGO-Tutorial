from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("nav_hw2_navigation")
    map_file = PathJoinSubstitution([package_share, "map", "map.pgm"])
    config_file = PathJoinSubstitution([package_share, "config", "nav_hw2.yaml"])
    inner_launch = PathJoinSubstitution(
        [package_share, "launch", "nav_hw2_nav2.launch.py"]
    )
    rviz_enabled = LaunchConfiguration("rviz")

    simulation_node = Node(
        package="nav_hw2_navigation",
        executable="simulation_node",
        name="simulation_node",
        output="screen",
        parameters=[
            config_file,
            {
                "map_file": map_file,
                "resolution": 0.05,
                "origin_x": -15.0,
                "origin_y": -1.0,
                "map_frame": "map",
                "odom_frame": "odom",
                "base_frame": "base_link",
                "initial_pose": [0.0, 0.0, 0.0],
            },
        ],
    )

    nav2_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(inner_launch),
        launch_arguments={"rviz": rviz_enabled}.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
                description="Start RViz2 with the supplied navigation layout",
            ),
            simulation_node,
            nav2_stack,
        ]
    )
