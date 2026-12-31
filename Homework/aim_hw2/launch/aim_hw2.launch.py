import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("aim_hw2")
    urdf_path = os.path.join(pkg_share, "urdf", "gimbal.urdf")
    rviz_path = os.path.join(pkg_share, "rviz", "aim_hw2.rviz")

    with open(urdf_path, "r", encoding="utf-8") as f:
        robot_description = f.read()

    use_answer = LaunchConfiguration("use_answer")
    rviz_enabled = LaunchConfiguration("rviz")

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}],
    )

    sim_publisher_node = Node(
        package="aim_hw2",
        executable="sim_publisher_node",
        name="sim_publisher_node",
        output="screen",
    )

    auto_aim_student_node = Node(
        package="aim_hw2",
        executable="auto_aim_node",
        name="auto_aim_node",
        output="screen",
        condition=UnlessCondition(use_answer),
    )

    auto_aim_answer_node = Node(
        package="aim_hw2",
        executable="auto_aim_answer",
        name="auto_aim_node",
        output="screen",
        condition=IfCondition(use_answer),
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_path],
        condition=IfCondition(rviz_enabled),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_answer",
                default_value="false",
                description="Run reference solution (auto_aim_answer) instead of student template (auto_aim_node).",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
                description="Launch RViz2 visualization.",
            ),
            robot_state_publisher_node,
            sim_publisher_node,
            auto_aim_student_node,
            auto_aim_answer_node,
            rviz_node,
        ]
    )
