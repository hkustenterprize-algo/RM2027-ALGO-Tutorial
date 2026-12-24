from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution([
        FindPackageShare('sentry_sim_pkg'),
        'config',
        'params.yaml',
    ])

    container = ComposableNodeContainer(
        name='sentry_component_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='sentry_sim_pkg',
                plugin='RM2027::SentryControllerComponent',
                name='sentry_controller',
                parameters=[params],
            ),
            ComposableNode(
                package='sentry_sim_pkg',
                plugin='RM2027::CommandSimulatorComponent',
                name='command_simulator',
                parameters=[params],
            ),
        ],
        output='screen',
    )

    monitor = Node(
        package='sentry_sim_pkg',
        executable='sentry_monitor',
        name='sentry_monitor',
        output='screen',
    )

    return LaunchDescription([
        container,
        monitor,
    ])