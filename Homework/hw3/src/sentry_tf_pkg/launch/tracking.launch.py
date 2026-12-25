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
    rviz_file = str(package_share / "rviz" / "sentry_tf.rviz")

    return LaunchDescription(
        [
            DeclareLaunchArgument("rviz", default_value="true"),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[
                    {"robot_description": ParameterValue(robot_description, value_type=str)}
                ],
                output="screen",
            ),
            Node(
                package="sentry_tf_pkg",
                executable="sentry_motion_node",
                # 保留底盘 TF，把原来的摆头动作移到另一个话题。
                remappings=[("/joint_states", "/patrol_joint_states")],
                output="screen",
            ),
            Node(
                package="sentry_tf_pkg",
                executable="gimbal_tracker",
                output="screen",
            ),
            Node(
                package="sentry_tf_pkg",
                executable="fake_vision_detector",
                name="fake_vision_detector",
                namespace="/",
                parameters=[params_file, {"moving_target": True}],
                output="screen",
            ),
            Node(
                package="sentry_tf_pkg",
                executable="armor_localizer",
                parameters=[params_file],
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", rviz_file],
                condition=IfCondition(LaunchConfiguration("rviz")),
                output="screen",
            ),
        ]
    )
