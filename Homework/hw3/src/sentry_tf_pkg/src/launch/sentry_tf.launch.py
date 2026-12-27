import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('sentry_tf_pkg')

    urdf_file = os.path.join(pkg_share, 'urdf', 'sentry_camera.urdf')
    params_file = os.path.join(pkg_share, 'config', 'params.yaml')
    rviz_file = os.path.join(pkg_share, 'rviz', 'sentry_tf.rviz')

    with open(urdf_file, 'r', encoding='utf-8') as f:
        robot_description = f.read()

    use_rviz = LaunchConfiguration('rviz')

    return LaunchDescription([
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Whether to start RViz2'),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen'),

        Node(
            package='sentry_tf_pkg',
            executable='sentry_motion_node',
            output='screen'),

        Node(
            package='sentry_tf_pkg',
            executable='fake_vision_detector',
            parameters=[params_file],
            output='screen'),

        Node(
            package='sentry_tf_pkg',
            executable='armor_localizer',
            parameters=[params_file],
            output='screen'),

        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_file],
            condition=IfCondition(use_rviz),
            output='screen'),
    ])