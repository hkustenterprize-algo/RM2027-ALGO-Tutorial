from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("hw6_localization")
    rviz_enabled = LaunchConfiguration("rviz")
    map_file = PathJoinSubstitution([package_share, "map", "map.pgm"])
    config_file = PathJoinSubstitution([package_share, "config", "hw6.yaml"])
    rviz_config = PathJoinSubstitution([package_share, "rviz", "hw6_odometry.rviz"])

    common_parameters = {
        "map_file": map_file,
        "resolution": 0.05,
        "origin_x": -7.5,
        "origin_y": -0.5,
        "wall_height": 5.0,
        "wall_sample_step": 0.2,
        "sensor_height": 0.3,
        "map_frame": "map",
        "base_frame": "base_link",
        "initial_pose": [0.0, 0.0, 0.0],
    }

    simulation_node = Node(
        package="hw6_localization",
        executable="simulation_node",
        name="simulation_node",
        output="screen",
        parameters=[config_file, common_parameters],
    )

    # 定位节点负责 map -> odom，里程计节点负责 odom -> base_link。
    localization_parameters = dict(common_parameters)
    localization_parameters.update({
        "publish_map_to_odom": True,
        "odom_frame": "odom",
    })
    localization_node = Node(
        package="hw6_localization",
        executable="localization_node",
        name="localization_node",
        output="screen",
        parameters=[config_file, localization_parameters],
    )

    odometry_parameters = dict(common_parameters)
    odometry_parameters.update({"map_frame": "odom"})
    odometry_node = Node(
        package="hw6_localization",
        executable="odometry_node",
        name="odometry_node",
        output="screen",
        parameters=[config_file, odometry_parameters],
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
        odometry_node,
        rviz_node,
    ])
