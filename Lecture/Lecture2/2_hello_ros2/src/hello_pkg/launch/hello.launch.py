from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    params = PathJoinSubstitution([
        FindPackageShare('hello_pkg'),
        'config',
        'params.yaml',
    ]) # 参数路径

    return LaunchDescription([
        Node(
            package='hello_pkg',
            executable='hello_node',
            parameters=[params] # 读取参数
        ),
        Node(
            package='hello_pkg',
            executable='hi_node'
        ),
    ])