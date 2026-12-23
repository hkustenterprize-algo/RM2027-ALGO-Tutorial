from launch import LaunchDescription
from launch_ros.actions import Node, ComposableNodeContainer
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.descriptions import ComposableNode

def generate_launch_description():
    params = PathJoinSubstitution([
        FindPackageShare('sentry_sim_pkg'),
        'config',
        'params.yaml',
    ]) # 参数路径

    return LaunchDescription([
        ComposableNodeContainer(
            name='command_simulator_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            composable_node_descriptions=[
                ComposableNode(
                    package='sentry_sim_pkg',
                    plugin='RM2027::CommandSimulatorComponent',
                    parameters=[params] # 读取参数
                ),git 
            ],
        ),
        ComposableNodeContainer(
            name='sentry_controller_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            composable_node_descriptions=[
                ComposableNode(
                    package='sentry_sim_pkg',
                    plugin='RM2027::SentryControllerComponent',
                    parameters=[params],
                ),
            ],
        ),
        Node(
            package='sentry_sim_pkg',
            executable='sentry_monitor'
        )
    ])