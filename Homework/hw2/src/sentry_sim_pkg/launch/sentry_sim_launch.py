import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('sentry_sim_pkg')
    params_file = os.path.join(pkg_share, 'config', 'params.yaml')

    monitor = Node(
        package='sentry_sim_pkg',
        executable='sentry_monitor',
        name='sentry_monitor',
        output='screen',
    )

    controller = Node(
        package='sentry_sim_pkg',
        executable='sentry_controller',
        name='sentry_controller',
        output='screen',
        parameters=[params_file],
    )

    simulator = Node(
        package='sentry_sim_pkg',
        executable='command_simulator',
        name='command_simulator',
        output='screen',
        parameters=[params_file],
    )

    return LaunchDescription([monitor, controller, simulator])