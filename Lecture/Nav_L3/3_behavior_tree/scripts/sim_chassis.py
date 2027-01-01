#!/usr/bin/env python3
"""
极简运动学底盘仿真器（用于 3_behavior_tree 双层行为树完整 Nav2 演示）：
  - 注意：本脚本不含任何 Planner / Controller ActionClient 胶水代码！
  - 在 RViz2 点 2D Goal Pose 后，由上层 sentry_bt_node 接收 /goal_pose 并派发 /navigate_to_pose 给 nav2_bt_navigator，
    按 nav_l3_bt.xml 自动调度规划 -> 平滑 -> 控制 -> 脱困全流程；
  - 本脚本只负责模拟真实底盘：收 /cmd_vel -> 积分位姿 -> 发 /odom、TF 与小车可视化。
"""
import math
import time
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry, Path
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray


def yaw_to_quat(yaw: float):
    return (0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw))


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class SimChassisNode(Node):
    def __init__(self):
        super().__init__("sim_chassis")
        self.x, self.y, self.yaw = 0.0, 0.0, 0.0
        self.vx, self.wz = 0.0, 0.0
        self.last_cmd_time = 0.0
        self.dt = 0.02  # 50 Hz

        self.tf_pub = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.traj_pub = self.create_publisher(Path, "/sim/trajectory", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/sim/robot", 10)

        self.traj = Path()
        self.traj.header.frame_id = "map"

        self.create_subscription(Twist, "/cmd_vel", self.on_cmd_vel, 10)
        self.create_subscription(PoseWithCovarianceStamped, "/initialpose", self.on_initialpose, 10)
        self.create_subscription(PoseStamped, "/goal_pose", self.on_goal_clear_traj, 10)
        self.create_timer(self.dt, self.step_sim)
        self.get_logger().info("极简底盘就绪：请在 RViz2 用 2D Goal Pose 点目标，或发布 /low_hp 触发抢占回补给！")

    def on_cmd_vel(self, msg: Twist):
        self.vx = float(msg.linear.x)
        self.wz = float(msg.angular.z)
        self.last_cmd_time = time.monotonic()

    def on_initialpose(self, msg: PoseWithCovarianceStamped):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = quat_to_yaw(msg.pose.pose.orientation)
        self.vx = self.wz = 0.0
        self.traj.poses.clear()
        self.traj_pub.publish(self.traj)

    def on_goal_clear_traj(self, msg: PoseStamped):
        self.traj.poses.clear()
        self.get_logger().info(f"收到新目标 ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f})，已交由上层 sentry_bt_node 接管")

    def step_sim(self):
        if time.monotonic() - self.last_cmd_time > 0.4:
            self.vx = self.wz = 0.0

        self.x += self.vx * math.cos(self.yaw) * self.dt
        self.y += self.vx * math.sin(self.yaw) * self.dt
        self.yaw = math.atan2(math.sin(self.yaw + self.wz * self.dt), math.cos(self.yaw + self.wz * self.dt))

        now = self.get_clock().now().to_msg()
        _, _, qz, qw = yaw_to_quat(self.yaw)

        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = "odom"
        t.child_frame_id = "base_link"
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_pub.sendTransform(t)

        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = self.vx
        odom.twist.twist.angular.z = self.wz
        self.odom_pub.publish(odom)

        if not self.traj.poses or math.hypot(
            self.x - self.traj.poses[-1].pose.position.x,
            self.y - self.traj.poses[-1].pose.position.y,
        ) >= 0.05:
            ps = PoseStamped()
            ps.header.stamp = now
            ps.header.frame_id = "map"
            ps.pose.position.x = self.x
            ps.pose.position.y = self.y
            ps.pose.position.z = 0.04
            ps.pose.orientation.z = qz
            ps.pose.orientation.w = qw
            self.traj.poses.append(ps)
            self.traj.header.stamp = now
            self.traj_pub.publish(self.traj)

        arr = MarkerArray()
        disk = Marker()
        disk.header.stamp = now
        disk.header.frame_id = "base_link"
        disk.ns = "robot"
        disk.id = 0
        disk.type = Marker.CYLINDER
        disk.scale.x = disk.scale.y = 0.50
        disk.scale.z = 0.14
        disk.pose.position.z = 0.07
        disk.color.r, disk.color.g, disk.color.b, disk.color.a = 0.15, 0.75, 0.95, 0.90
        arr.markers.append(disk)

        arrow = Marker()
        arrow.header.stamp = now
        arrow.header.frame_id = "base_link"
        arrow.ns = "robot"
        arrow.id = 1
        arrow.type = Marker.ARROW
        arrow.scale.x = 0.45
        arrow.scale.y = 0.10
        arrow.scale.z = 0.10
        arrow.pose.position.z = 0.16
        arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = 0.10, 0.95, 0.35, 1.0
        arr.markers.append(arrow)
        self.marker_pub.publish(arr)


def main():
    rclpy.init()
    node = SimChassisNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
