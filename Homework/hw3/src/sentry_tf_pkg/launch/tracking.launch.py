from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_share = Path(get_package_share_directory("sentry_tf_pkg"))
    robot_description = (package_share / "urdf" / "sentry_camera.urdf").read_text(
        encoding="utf-8"
    )
    params_file = str(package_share / "config" / "params.yaml")
    tracking_params_file = str(package_share / "config" / "tracking.yaml")

    return LaunchDescription(
        [
            DeclareLaunchArgument("rviz", default_value="true"),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[
                    {
                        "robot_description": ParameterValue(robot_description, value_type=str),
                        "publish_frequency": 100.0,
                    }
                ],
                output="screen",
            ),
            Node(
                package="sentry_tf_pkg",
                executable="sentry_motion_node",
                parameters=[{"publish_joint_states": False}],
                output="screen",
            ),
            Node(
                package="sentry_tf_pkg",
                executable="fake_vision_detector",
                parameters=[tracking_params_file],
                output="screen",
            ),
            Node(
                package="sentry_tf_pkg",
                executable="armor_localizer",
                parameters=[params_file],
                output="screen",
            ),
            Node(
                package="sentry_tf_pkg",
                executable="gimbal_tracker",
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", str(package_share / "rviz" / "sentry_tf.rviz")],
                condition=IfCondition(LaunchConfiguration("rviz")),
                output="screen",
            ),
        ]
    )
