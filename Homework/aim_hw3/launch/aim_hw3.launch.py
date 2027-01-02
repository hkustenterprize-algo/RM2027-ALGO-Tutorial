import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("aim_hw3")
    urdf_path = os.path.join(pkg_share, "urdf", "offset_gimbal.urdf")
    rviz_path = os.path.join(pkg_share, "rviz", "aim_hw3.rviz")

    with open(urdf_path, "r", encoding="utf-8") as f:
        robot_description = f.read()

    rviz_enabled = LaunchConfiguration("rviz")
    use_answer = LaunchConfiguration("use_answer")

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}],
    )

    sim_arena_node = Node(
        package="aim_hw3",
        executable="sim_arena_node",
        name="sim_arena_node",
        output="screen",
    )

    commander_student_node = Node(
        package="aim_hw3",
        executable="aim_commander_node",
        name="aim_commander_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("run_student")),
    )

    commander_answer_node = Node(
        package="aim_hw3",
        executable="aim_commander_answer",
        name="aim_commander_node",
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
            DeclareLaunchArgument("rviz", default_value="true", description="Launch RViz2."),
            DeclareLaunchArgument("use_answer", default_value="false", description="Run reference solution."),
            DeclareLaunchArgument("run_student", default_value="true", description="Run student commander node."),
            robot_state_publisher_node,
            sim_arena_node,
            commander_student_node,
            commander_answer_node,
            rviz_node,
        ]
    )
