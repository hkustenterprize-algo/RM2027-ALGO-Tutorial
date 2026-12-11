from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    rviz_config = PathJoinSubstitution(
        [FindPackageShare("tf2_demo"), "rviz", "tf2_demo.rviz"]
    )

    return LaunchDescription(
        [
            Node(
                package="tf2_demo",
                executable="tf2_broadcaster",
                output="screen",
            ),
            Node(
                package="tf2_demo",
                executable="tf2_listener",
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", rviz_config],
                output="screen",
            ),
        ]
    )
