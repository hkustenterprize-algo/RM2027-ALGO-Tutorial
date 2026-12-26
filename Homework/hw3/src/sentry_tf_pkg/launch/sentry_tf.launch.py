# 1. 导入模块
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():

    # 2. 获取 package_share
    package_share = Path(
        get_package_share_directory("sentry_tf_pkg")
    )

    # 3. 获取 URDF、YAML、RViz 路径
    urdf_path = package_share / "urdf" / "sentry_camera.urdf"
    params_path = package_share / "config" / "params.yaml"
    rviz_path = package_share / "rviz" / "sentry_tf.rviz"

    # 4. 读取 URDF 内容
    robot_description = urdf_path.read_text(encoding="utf-8")

    # 5. 声明 rviz 参数
    rviz_arg = DeclareLaunchArgument(
        "rviz",
        default_value="true",
        description="Whether to launch Rviz2"
    )

    # 6. 创建五个节点
    robot_state_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {
                "robot_description": ParameterValue(
                    robot_description,
                    value_type=str
                ),
                "publish_frequency": 100.0,
            }
        ],
        output="screen",
    )

    motion_node = Node(
        package="sentry_tf_pkg",
        executable="sentry_motion_node",
        output="screen",
    )

    vision_node = Node(
        package="sentry_tf_pkg",
        executable="fake_vision_detector",
        parameters=[str(params_path)],
        output="screen",
    )

    localizer_node = Node(
        package="sentry_tf_pkg",
        executable="armor_localizer",
        parameters=[str(params_path)],
        output="screen",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", str(rviz_path)],
        condition=IfCondition(LaunchConfiguration("rviz")),
        output="screen",
    )


    # 7. 返回启动描述
    return LaunchDescription([
        rviz_arg,
        robot_state_node,
        motion_node,
        vision_node,
        localizer_node,
        rviz_node,
    ])