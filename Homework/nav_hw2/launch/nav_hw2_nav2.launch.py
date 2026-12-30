from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("nav_hw2_navigation")
    config_file = PathJoinSubstitution([package_share, "config", "nav_hw2.yaml"])
    rviz_config = PathJoinSubstitution([package_share, "rviz", "nav_hw2.rviz"])
    rviz_enabled = LaunchConfiguration("rviz")

    # ------------------------------------------------------------------
    # Example: Nav2 Controller Server.
    # The controller_server and local_costmap sections in config/nav_hw2.yaml
    # are already filled in, so this node can be used as a template for
    # the other Nav2 servers below.
    # ------------------------------------------------------------------
    controller_server = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        output="screen",
        parameters=[config_file],
    )

    # ------------------------------------------------------------------
    # TODO(student): add the remaining Nav2 nodes.
    #
    # The node definitions below are intentionally left for you to write.
    # Use the controller_server example above and the matching sections in
    # config/nav_hw2.yaml as references:
    #
    # 1. Nav2 Lifecycle Manager:
    #      nav2_lifecycle_manager/lifecycle_manager
    #    Set autostart and node_names so it manages every Nav2 server you
    #    start (planner_server, controller_server, behavior_server,
    #    bt_navigator).
    
    planner_server = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        output="screen",
        parameters=[config_file],
    )

    # 2. Nav2 Planner Server:
    #      nav2_planner/planner_server
    #    Load config_file. Fill in planner_server and global_costmap in
    #    config/nav_hw2.yaml (including the Theta* planner plugin).
    #
    behavior_server = Node(
        package="nav2_behaviors",
        executable="behavior_server",
        name="behavior_server",
        output="screen",
        parameters=[config_file],
        remappings=[("cmd_vel", "cmd_vel_nav")],
    )

    # 3. Nav2 Behavior Server:
    #      nav2_behaviors/behavior_server
    #    Load config_file. Fill in behavior_server in config/nav_hw2.yaml
    #    (Spin, BackUp and Wait).
    #
    bt_navigator = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        name="bt_navigator",
        output="screen",
        parameters=[config_file],
    )

    # 4. Nav2 BT Navigator:
    #      nav2_bt_navigator/bt_navigator
    #    Load config_file. Use the default behavior tree installed by
    #    nav2_bt_navigator under behavior_trees/
    #    (navigate_to_pose_w_replanning_and_recovery.xml) through the
    #    default_nav_to_pose_bt_xml parameter.
    #
    lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager",
        output="screen",
        parameters=[
            {
                "autostart": True,
                "node_names": [
                    "planner_server",
                    "controller_server",
                    "behavior_server",
                    "bt_navigator",
                ],
            }
        ],
    )

    # Add every node you enable to the LaunchDescription below.
    # ------------------------------------------------------------------

    # The RViz2 configuration is provided for you: it shows the map, the
    # Nav2 global costmap, the simulated robot, the laser scan and the path.
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        condition=IfCondition(rviz_enabled),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
                description="Start RViz2",
            ),
            lifecycle_manager,
            planner_server,
            controller_server,
            behavior_server,
            bt_navigator,
            rviz_node,
        ]
    )
