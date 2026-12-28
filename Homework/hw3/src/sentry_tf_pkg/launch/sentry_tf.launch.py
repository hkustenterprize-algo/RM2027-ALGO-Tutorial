import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('sentry_tf_pkg')
    default_model_path = os.path.join(pkg_share, 'urdf/sentry_camera.urdf')

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}]
        ),
        Node(
            package='sentry_tf_pkg',
            executable='sentry_motion_node',
            name='sentry_motion_node',
            output='screen',
        )
    ])