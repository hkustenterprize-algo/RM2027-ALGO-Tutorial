import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    pkg_share = get_package_share_directory('sentry_tf_pkg')

    urdf_path = os.path.join(pkg_share, 'urdf', 'sentry_camera.urdf')
    params_path = os.path.join(pkg_share, 'config', 'params.yaml')
    rviz_path = os.path.join(pkg_share, 'rviz', 'sentry_tf.rviz')

    #声明一下rviz参数
    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Whether to launch RViz2'
    )

    #URDF要先读取
    with open(urdf_path, 'r') as f:
        robot_description = f.read()

    return LaunchDescription([
        rviz_arg,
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
        ),
        Node(
            package='sentry_tf_pkg',
            executable='fake_vision_detector',
            name='fake_vision_detector',
            output='screen',
            parameters=[params_path],
        ),
        Node(
            package='sentry_tf_pkg',
            executable='armor_localizer',
            name='armor_localizer',
            output='screen',
            parameters=[params_path],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_path],
            condition=IfCondition(LaunchConfiguration('rviz')),
        )
    ])