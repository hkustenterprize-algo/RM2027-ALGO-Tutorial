#!/usr/bin/env python3
"""
RViz2 互动桥接脚本：
- 默认模式（minimal_nav2_demo.launch.py）：调用 GridBased 插件，在 RViz2 画出单条亮绿线 (/plan)；
- 对比模式（--compare，planner_compare_demo.launch.py）：依次调用 Dijkstra / AStar / ThetaStar
  三个插件，分别发布到 /plan_dijkstra(蓝) /plan_astar(绿) /plan_theta_star(橙)，并在终端打印对比数据。
"""
import math
import sys
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Path
from nav2_msgs.action import ComputePathToPose
from tf2_ros import TransformBroadcaster

COMPARE_PLANNERS = [
    ("Dijkstra",  "[蓝] Dijkstra  (NavFn)    ", "/plan_dijkstra",   0.02),
    ("AStar",     "[绿] A*        (Smac2D)   ", "/plan_astar",      0.04),
    ("ThetaStar", "[橙] Theta*    (ThetaStar)", "/plan_theta_star", 0.06),
]


def path_length(path_msg: Path) -> float:
    poses = path_msg.poses
    return sum(
        math.hypot(
            poses[i + 1].pose.position.x - poses[i].pose.position.x,
            poses[i + 1].pose.position.y - poses[i].pose.position.y,
        )
        for i in range(len(poses) - 1)
    )


class GoalToPlanBridge(Node):
    def __init__(self, compare_mode: bool):
        super().__init__("goal_to_plan_bridge")
        self.compare_mode = compare_mode
        self.tf_pub = TransformBroadcaster(self)
        self.plan_client = ActionClient(self, ComputePathToPose, "/compute_path_to_pose")

        if self.compare_mode:
            self.path_pubs = {
                pid: self.create_publisher(Path, topic, 10)
                for pid, _, topic, _ in COMPARE_PLANNERS
            }
        else:
            self.path_pubs = {}

        # 小车当前起点位姿（默认在地图原点 (0, 0)）
        self.x, self.y, self.qz, self.qw = 0.0, 0.0, 0.0, 1.0
        self.create_timer(0.05, self.publish_tf)  # 20 Hz 广播 odom -> base_link

        self.pending = []
        self.current_goal = None
        self.req_start_time = 0.0

        self.create_subscription(PoseWithCovarianceStamped, "/initialpose", self.on_initialpose, 10)
        self.create_subscription(PoseStamped, "/goal_pose", self.on_goal, 10)
        if self.compare_mode:
            self.get_logger().info("就绪（多算法对比模式）：用 2D Pose Estimate 设起点，用 2D Goal Pose 同屏对比 蓝(Dijkstra)/绿(A*)/橙(Theta*)")
        else:
            self.get_logger().info("就绪：在 RViz2 中用 2D Pose Estimate 设起点，用 2D Goal Pose 点目标画路线")

    def publish_tf(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "odom"
        t.child_frame_id = "base_link"
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = self.qz
        t.transform.rotation.w = self.qw
        self.tf_pub.sendTransform(t)

    def on_initialpose(self, msg: PoseWithCovarianceStamped):
        p = msg.pose.pose
        self.x, self.y = p.position.x, p.position.y
        self.qz, self.qw = p.orientation.z, p.orientation.w
        self.get_logger().info(f"已更新起点 -> ({self.x:.2f}, {self.y:.2f})")

    def on_goal(self, msg: PoseStamped):
        if not self.plan_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn("未找到 /compute_path_to_pose Action Server")
            return
        gx, gy = msg.pose.position.x, msg.pose.position.y
        if not self.compare_mode:
            goal = ComputePathToPose.Goal()
            goal.goal = msg
            goal.planner_id = "GridBased"
            self.get_logger().info(f"收到目标 -> ({gx:.2f}, {gy:.2f})，请求规划...")
            self.plan_client.send_goal_async(goal)
            return

        self.current_goal = msg
        self.pending = list(COMPARE_PLANNERS)
        self.get_logger().info(f"========== 起点 ({self.x:.2f}, {self.y:.2f}) -> 目标 ({gx:.2f}, {gy:.2f}) ==========")
        self._dispatch_next()

    def _dispatch_next(self):
        if not self.pending or self.current_goal is None:
            return
        pid, label, topic, z_off = self.pending.pop(0)
        goal = ComputePathToPose.Goal()
        goal.goal = self.current_goal
        goal.planner_id = pid
        self.req_start_time = time.perf_counter()
        fut = self.plan_client.send_goal_async(goal)
        fut.add_done_callback(lambda f, info=(pid, label, z_off): self._on_goal_response(f, info))

    def _on_goal_response(self, fut, info):
        goal_handle = fut.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().warn(f"  {info[1]}: 请求被拒绝")
            self._dispatch_next()
            return
        res_fut = goal_handle.get_result_async()
        res_fut.add_done_callback(lambda f, inf=info: self._on_result(f, inf))

    def _on_result(self, fut, info):
        pid, label, z_off = info
        elapsed_ms = (time.perf_counter() - self.req_start_time) * 1000.0
        path = fut.result().result.path
        if path.poses:
            for ps in path.poses:
                ps.pose.position.z = z_off
            self.path_pubs[pid].publish(path)
            plen = path_length(path)
            self.get_logger().info(
                f"  {label}: 耗时 {elapsed_ms:5.1f} ms | 路径长 {plen:6.2f} m | 路点数 {len(path.poses):4d}"
            )
        else:
            self.get_logger().warn(f"  {label}: 未找到可行路径（目标点可能在障碍或未知区）")
        self._dispatch_next()


def main():
    compare_mode = "--compare" in sys.argv
    rclpy.init()
    node = GoalToPlanBridge(compare_mode=compare_mode)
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
