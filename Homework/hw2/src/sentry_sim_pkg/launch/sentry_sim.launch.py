from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    params = PathJoinSubstitution([
        FindPackageShare('sentry_sim_pkg'),
        'config',
        'params.yaml',
    ]) # 参数路径

    return LaunchDescription([
        Node(
            package='sentry_sim_pkg',
            executable='command_simulator',
            parameters=[params] # 读取参数
        ),
        Node(
            package='sentry_sim_pkg',
            executable='sentry_controller',
            parameters=[params] # 读取参数
        ),
        Node(
            package='sentry_sim_pkg',
            executable='sentry_monitor'
        ),
    ])
