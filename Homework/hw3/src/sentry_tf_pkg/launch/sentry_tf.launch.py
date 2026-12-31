import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('sentry_tf_pkg')
    params = os.path.join(pkg, 'config', 'params.yaml')
    rviz_cfg = os.path.join(pkg, 'rviz', 'sentry_tf.rviz')
    with open(os.path.join(pkg, 'urdf', 'sentry_camera.urdf'), encoding='utf-8') as f:
        urdf = f.read()

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        # 默认20Hz会偶尔丢帧, 调高一点
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf, 'publish_frequency': 100.0}]),
        Node(package='sentry_tf_pkg', executable='sentry_motion_node', output='screen'),
        Node(package='sentry_tf_pkg', executable='fake_vision_detector', parameters=[params], output='screen'),
        Node(package='sentry_tf_pkg', executable='armor_localizer', parameters=[params], output='screen'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
