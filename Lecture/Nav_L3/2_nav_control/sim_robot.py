#!/usr/bin/env python3
"""
Nav L3 轻量运动学小车仿真 + 导航驱动脚本（无需 colcon 编译）：
- 订阅 /cmd_vel（经 velocity_smoother 限加速度后的速度指令），50 Hz 积分更新小车位姿
- 发布 /odom、TF (odom -> base_link)、小车蓝色圆盘+绿箭头 (/sim/robot) 和橙色历史轨迹 (/sim/trajectory)
- 在 RViz2 点 "2D Goal Pose" 后：先调 /compute_path_to_pose 规划绿线，再调 /follow_path 驱动真实 Nav2 控制器闭环跟踪
- 运行中可用 ros2 param set /sim_robot controller MPPI（或 RPP）随时切换控制器
"""
import math
import sys
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry, Path
from nav2_msgs.action import ComputePathToPose, FollowPath
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray


def yaw_to_quat(yaw: float):
    return (0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw))


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def path_length(path_msg: Path) -> float:
    p = path_msg.poses
    return sum(math.hypot(p[i + 1].pose.position.x - p[i].pose.position.x,
                          p[i + 1].pose.position.y - p[i].pose.position.y)
               for i in range(len(p) - 1))


class SimRobotNode(Node):
    def __init__(self, default_controller: str):
        super().__init__("sim_robot")
        self.declare_parameter("controller", default_controller)

        # 小车状态（初始在原点）
        self.x, self.y, self.yaw = 0.0, 0.0, 0.0
        self.vx, self.wz = 0.0, 0.0
        self.last_cmd_time = 0.0
        self.dt = 0.02  # 50 Hz 仿真步长

        # 统计本趟跟踪数据
        self.run_start = 0.0
        self.driven_dist = 0.0
        self.planned_len = 0.0
        self.peak_v = 0.0
        self.active_follow_handle = None

        self.tf_pub = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.traj_pub = self.create_publisher(Path, "/sim/trajectory", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/sim/robot", 10)

        self.traj = Path()
        self.traj.header.frame_id = "map"

        self.plan_client = ActionClient(self, ComputePathToPose, "/compute_path_to_pose")
        self.follow_client = ActionClient(self, FollowPath, "/follow_path")

        self.create_subscription(Twist, "/cmd_vel", self.on_cmd_vel, 10)
        self.create_subscription(PoseWithCovarianceStamped, "/initialpose", self.on_initialpose, 10)
        self.create_subscription(PoseStamped, "/goal_pose", self.on_goal, 10)
        self.create_timer(self.dt, self.step_sim)

        ctrl = self.get_parameter("controller").value
        self.get_logger().info(
            f"就绪（当前控制器: {ctrl}）：在 RViz2 用 2D Goal Pose 点目标，"
            f"或执行 ros2 param set /sim_robot controller MPPI 切换控制器"
        )

    def on_cmd_vel(self, msg: Twist):
        self.vx = float(msg.linear.x)
        self.wz = float(msg.angular.z)
        self.last_cmd_time = time.monotonic()
        self.peak_v = max(self.peak_v, abs(self.vx))

    def on_initialpose(self, msg: PoseWithCovarianceStamped):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        self.yaw = quat_to_yaw(msg.pose.pose.orientation)
        self.vx = self.wz = 0.0
        self.traj.poses.clear()
        self.traj_pub.publish(self.traj)
        self.step_sim()
        self.get_logger().info(f"重置起点 -> ({self.x:.2f}, {self.y:.2f}, yaw={math.degrees(self.yaw):.0f}°)")

    def step_sim(self):
        # 超过 0.4s 没收到速度指令就自动停稳
        if time.monotonic() - self.last_cmd_time > 0.4:
            self.vx = self.wz = 0.0

        dx = self.vx * math.cos(self.yaw) * self.dt
        dy = self.vx * math.sin(self.yaw) * self.dt
        self.x += dx
        self.y += dy
        self.yaw = math.atan2(math.sin(self.yaw + self.wz * self.dt),
                              math.cos(self.yaw + self.wz * self.dt))
        self.driven_dist += math.hypot(dx, dy)

        now = self.get_clock().now().to_msg()
        qx, qy, qz, qw = yaw_to_quat(self.yaw)

        # 1. 广播 TF: odom -> base_link
        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = "odom"
        t.child_frame_id = "base_link"
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_pub.sendTransform(t)

        # 2. 发布 /odom（供 controller_server 和 velocity_smoother 读取当前速度）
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

        # 3. 追加实际轨迹点（每移动 >= 5 cm 记录一点，避免点数爆炸）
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

        # 4. 发布小车圆盘 + 车头方向箭头 Marker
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

    def on_goal(self, msg: PoseStamped):
        if not self.plan_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn("planner_server 尚未就绪")
            return
        if not self.follow_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn("controller_server 尚未就绪")
            return

        # 取消上一次仍在进行的跟踪任务
        if self.active_follow_handle is not None:
            self.active_follow_handle.cancel_goal_async()
            self.active_follow_handle = None

        self.traj.poses.clear()
        self.driven_dist = 0.0
        self.peak_v = 0.0

        req = ComputePathToPose.Goal()
        req.goal = msg
        req.goal.header.frame_id = "map"
        req.planner_id = "GridBased"
        req.use_start = False

        ctrl = str(self.get_parameter("controller").value).upper()
        self.get_logger().info(
            f"========== 新目标 ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f}) | 控制器: {ctrl} =========="
        )
        self.plan_client.send_goal_async(req).add_done_callback(
            lambda f: self._on_plan_goal_resp(f, ctrl)
        )

    def _on_plan_goal_resp(self, fut, ctrl: str):
        gh = fut.result()
        if not gh.accepted:
            self.get_logger().warn("规划请求被拒绝")
            return
        gh.get_result_async().add_done_callback(lambda f: self._on_plan_result(f, ctrl))

    def _on_plan_result(self, fut, ctrl: str):
        path = fut.result().result.path
        if not path.poses:
            self.get_logger().warn("未找到可行路径（请避开障碍物重新点选）")
            return
        self.planned_len = path_length(path)
        self.run_start = time.monotonic()
        self.get_logger().info(f"规划完成：路径长 {self.planned_len:.2f} m，交给 {ctrl} 闭环跟踪...")

        fgoal = FollowPath.Goal()
        fgoal.path = path
        fgoal.controller_id = ctrl
        fgoal.goal_checker_id = "general_goal_checker"
        fgoal.progress_checker_id = "progress_checker"
        self.follow_client.send_goal_async(fgoal).add_done_callback(
            lambda f: self._on_follow_goal_resp(f, ctrl)
        )

    def _on_follow_goal_resp(self, fut, ctrl: str):
        gh = fut.result()
        if not gh.accepted:
            self.get_logger().warn(f"控制器 {ctrl} 拒绝了跟踪请求")
            return
        self.active_follow_handle = gh
        gh.get_result_async().add_done_callback(lambda f: self._on_follow_done(f, ctrl))

    def _on_follow_done(self, fut, ctrl: str):
        elapsed = time.monotonic() - self.run_start
        status = fut.result().status
        self.active_follow_handle = None
        if status == 4:  # SUCCEEDED
            self.get_logger().info(
                f"[{ctrl}] 到达终点！用时 {elapsed:.2f} s | 规划长 {self.planned_len:.2f} m | "
                f"实走长 {self.driven_dist:.2f} m | 峰值线速度 {self.peak_v:.2f} m/s"
            )
        else:
            self.get_logger().info(f"[{ctrl}] 跟踪结束（status={status}，用时 {elapsed:.2f} s）")


def main():
    default_ctrl = "RPP"
    for arg in sys.argv[1:]:
        if arg.upper() in ("RPP", "MPPI"):
            default_ctrl = arg.upper()
    rclpy.init()
    node = SimRobotNode(default_ctrl)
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
