#!/usr/bin/env python3
"""
RViz2 交互桥接脚本（自动由 traj_demo.launch.py 拉起）：
- 在 RViz2 点 2D Goal Pose 后：
  1. 调 planner_server (RawAStar) 得到原始锯齿折线 -> /plan_raw (红)
  2. 调 smoother_server (simple_smoother) -> /plan_simple (绿)
  3. 调 smoother_server (constrained_smoother) -> /plan_constrained (青蓝)
  4. 同时沿平滑路径放出两枚开环轨道滑块 (/traj_demo/cars，仅演示 velocity_smoother，未接入控制器)：
     - 灰车：直接执行突变速度 /cmd_vel_nav（瞬间起步/急刹）
     - 橙车：执行真实 velocity_smoother 限幅后的 /cmd_vel（平滑梯形加减速，箭头长度随速度渐变）
"""
import math
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped, TransformStamped, Twist
from nav_msgs.msg import Path
from nav2_msgs.action import ComputePathToPose, SmoothPath
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray


def path_stats(path_msg: Path):
    pts = [(p.pose.position.x, p.pose.position.y) for p in path_msg.poses]
    if len(pts) < 3:
        return 0.0, 0.0
    length = sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]) for i in range(len(pts) - 1))
    # 统计每 3 个点间的最大转折角（度），直观衡量折线锯齿程度
    max_deg = 0.0
    for i in range(1, len(pts) - 1):
        v1 = (pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
        v2 = (pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
        n1, n2 = math.hypot(*v1), math.hypot(*v2)
        if n1 > 1e-4 and n2 > 1e-4:
            cos_a = max(-1.0, min(1.0, (v1[0] * v2[0] + v1[1] * v2[1]) / (n1 * n2)))
            max_deg = max(max_deg, math.degrees(math.acos(cos_a)))
    return length, max_deg


def sample_along_path(pts, cum_s, s):
    """线性插值：按累计路程 s 在路径折线上连续取位置和切向角"""
    if s <= 0.0:
        x0, y0 = pts[0]
        x1, y1 = pts[1]
        return x0, y0, math.atan2(y1 - y0, x1 - x0)
    if s >= cum_s[-1]:
        x0, y0 = pts[-2]
        x1, y1 = pts[-1]
        return x1, y1, math.atan2(y1 - y0, x1 - x0)
    lo, hi = 0, len(cum_s) - 1
    while lo + 1 < hi:
        mid = (lo + hi) // 2
        if cum_s[mid] <= s:
            lo = mid
        else:
            hi = mid
    ds = cum_s[hi] - cum_s[lo]
    a = (s - cum_s[lo]) / ds if ds > 1e-6 else 0.0
    x = (1.0 - a) * pts[lo][0] + a * pts[hi][0]
    y = (1.0 - a) * pts[lo][1] + a * pts[hi][1]
    yaw = math.atan2(pts[hi][1] - pts[lo][1], pts[hi][0] - pts[lo][0])
    return x, y, yaw


class TrajRvizBridge(Node):
    def __init__(self):
        super().__init__("traj_rviz_bridge")
        self.tf_pub = TransformBroadcaster(self)
        self.plan_cli = ActionClient(self, ComputePathToPose, "/compute_path_to_pose")
        self.smooth_cli = ActionClient(self, SmoothPath, "/smooth_path")

        self.raw_pub = self.create_publisher(Path, "/plan_raw", 10)
        self.simple_pub = self.create_publisher(Path, "/plan_simple", 10)
        self.constrained_pub = self.create_publisher(Path, "/plan_constrained", 10)
        self.cmd_raw_pub = self.create_publisher(Twist, "/cmd_vel_nav", 10)
        self.cars_pub = self.create_publisher(MarkerArray, "/traj_demo/cars", 10)

        self.start_x, self.start_y, self.start_qz, self.start_qw = 0.0, 0.0, 0.0, 1.0
        self.raw_path = None

        # 两车竞速状态（对比原始阶跃速度 vs velocity_smoother 平滑速度）
        self.race_pts = []
        self.race_s = []
        self.race_active = False
        self.s_raw = 0.0
        self.s_smooth = 0.0
        self.v_raw = 0.0
        self.v_smooth = 0.0
        self.dt = 0.04  # 25 Hz

        self.create_subscription(Twist, "/cmd_vel", self.on_smooth_cmd, 10)
        self.create_subscription(PoseWithCovarianceStamped, "/initialpose", self.on_initialpose, 10)
        self.create_subscription(PoseStamped, "/goal_pose", self.on_goal, 10)
        self.create_timer(self.dt, self.on_timer)

        self.get_logger().info(
            "就绪！在 RViz2 中点 2D Goal Pose，即可同屏对比："
            "红(原始锯齿 A*) / 绿(SimpleSmoother) / 青(ConstrainedSmoother)，并观看两枚开环轨道滑块的梯形加减速对比（尚未接入控制器）！"
        )

    def on_smooth_cmd(self, msg: Twist):
        self.v_smooth = max(0.0, float(msg.linear.x))

    def on_initialpose(self, msg: PoseWithCovarianceStamped):
        self.start_x = msg.pose.pose.position.x
        self.start_y = msg.pose.pose.position.y
        self.start_qz = msg.pose.pose.orientation.z
        self.start_qw = msg.pose.pose.orientation.w
        self.race_active = False
        self.get_logger().info(f"更新起点 -> ({self.start_x:.2f}, {self.start_y:.2f})")

    def on_goal(self, msg: PoseStamped):
        if not self.plan_cli.wait_for_server(timeout_sec=1.0) or not self.smooth_cli.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn("planner_server 或 smoother_server 尚未就绪")
            return
        self.race_active = False
        req = ComputePathToPose.Goal()
        req.goal = msg
        req.goal.header.frame_id = "map"
        req.planner_id = "RawAStar"
        req.use_start = False
        self.get_logger().info(
            f"========== 新目标 ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f}) =========="
        )
        self.plan_cli.send_goal_async(req).add_done_callback(self._on_plan_resp)

    def _on_plan_resp(self, fut):
        gh = fut.result()
        if not gh.accepted:
            self.get_logger().warn("规划请求被拒绝")
            return
        gh.get_result_async().add_done_callback(self._on_plan_done)

    def _on_plan_done(self, fut):
        path = fut.result().result.path
        if len(path.poses) < 3:
            self.get_logger().warn("未找到可行路径（请点在空白自由区域）")
            return
        for ps in path.poses:
            ps.pose.position.z = 0.02
        self.raw_path = path
        self.raw_pub.publish(path)
        l_raw, d_raw = path_stats(path)
        self.get_logger().info(f"  [红] 原始 A* 折线        : 路径长 {l_raw:5.2f} m | 最大拐角 {d_raw:5.1f}°")
        self._call_smoother("simple_smoother")

    def _call_smoother(self, sid: str):
        g = SmoothPath.Goal()
        g.path = self.raw_path
        g.smoother_id = sid
        g.max_smoothing_duration.sec = 2
        g.check_for_collisions = True
        self.smooth_cli.send_goal_async(g).add_done_callback(lambda f: self._on_smooth_resp(f, sid))

    def _on_smooth_resp(self, fut, sid: str):
        gh = fut.result()
        if not gh.accepted:
            self.get_logger().warn(f"{sid} 拒绝请求")
            return
        gh.get_result_async().add_done_callback(lambda f: self._on_smooth_done(f, sid))

    def _on_smooth_done(self, fut, sid: str):
        sp = fut.result().result.path
        if not sp.poses:
            self.get_logger().warn(f"{sid} 返回空路径")
            return
        z_off = 0.05 if sid == "simple_smoother" else 0.08
        for ps in sp.poses:
            ps.pose.position.z = z_off
        l_s, d_s = path_stats(sp)
        if sid == "simple_smoother":
            self.simple_pub.publish(sp)
            self.get_logger().info(f"  [绿] SimpleSmoother      : 路径长 {l_s:5.2f} m | 最大拐角 {d_s:5.1f}°")
            self._start_race(sp)
            self._call_smoother("constrained_smoother")
        else:
            self.constrained_pub.publish(sp)
            self.get_logger().info(f"  [青] ConstrainedSmoother : 路径长 {l_s:5.2f} m | 最大拐角 {d_s:5.1f}°")

    def _start_race(self, path_msg: Path):
        pts = [(p.pose.position.x, p.pose.position.y) for p in path_msg.poses]
        cum_s = [0.0]
        for i in range(1, len(pts)):
            cum_s.append(cum_s[-1] + math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]))
        if cum_s[-1] < 0.2:
            return
        self.race_pts = pts
        self.race_s = cum_s
        self.s_raw = 0.0
        self.s_smooth = 0.0
        self.v_raw = 0.0
        self.v_smooth = 0.0
        self.race_active = True

    def on_timer(self):
        now = self.get_clock().now().to_msg()
        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = "odom"
        t.child_frame_id = "base_link"
        t.transform.translation.x = self.start_x
        t.transform.translation.y = self.start_y
        t.transform.rotation.z = self.start_qz
        t.transform.rotation.w = self.start_qw
        self.tf_pub.sendTransform(t)

        if not self.race_active:
            return

        total_s = self.race_s[-1]
        # 给 velocity_smoother 发送真实阶跃指令：距终点 > 1.2 m 时发满速 1.2 m/s，之后切 0 m/s 触发梯形减速
        # （停止距离 v^2/(2*a) = 1.2^2/(2*0.6) = 1.2 m，橙车正好优雅刹停在终点！）
        cmd = Twist()
        if self.s_smooth < max(0.0, total_s - 1.20):
            cmd.linear.x = 1.2
        else:
            cmd.linear.x = 0.0
        self.cmd_raw_pub.publish(cmd)

        # 灰车直接吃未平滑阶跃速度（到终点瞬间归零）
        self.v_raw = 1.2 if self.s_raw < total_s else 0.0
        self.s_raw = min(total_s, self.s_raw + self.v_raw * self.dt)
        # 橙车吃 velocity_smoother 限幅后的平滑速度 /cmd_vel
        self.s_smooth = min(total_s, self.s_smooth + self.v_smooth * self.dt)

        arr = MarkerArray()
        cars = [
            (0, self.s_raw,    self.v_raw,    (0.65, 0.68, 0.72, 0.75), "无平滑", 0.25),
            (1, self.s_smooth, self.v_smooth, (1.00, 0.55, 0.05, 0.95), "VelocitySmoother", 0.55),
        ]
        for cid, s_pos, v_val, rgba, label, z_txt in cars:
            x, y, yaw = sample_along_path(self.race_pts, self.race_s, s_pos)
            # 车身圆盘
            disk = Marker()
            disk.header.stamp = now
            disk.header.frame_id = "map"
            disk.ns = "cars"
            disk.id = cid * 10
            disk.type = Marker.CYLINDER
            disk.pose.position.x, disk.pose.position.y, disk.pose.position.z = x, y, 0.12 + 0.04 * cid
            disk.pose.orientation.w = 1.0
            disk.scale.x = disk.scale.y = 0.44
            disk.scale.z = 0.12
            disk.color.r, disk.color.g, disk.color.b, disk.color.a = rgba
            arr.markers.append(disk)

            # 速度长度箭头（长度正比于当前速度，直观看到梯形缓启缓停）
            arrow = Marker()
            arrow.header.stamp = now
            arrow.header.frame_id = "map"
            arrow.ns = "cars"
            arrow.id = cid * 10 + 1
            arrow.type = Marker.ARROW
            p0 = Point(x=x, y=y, z=0.22 + 0.04 * cid)
            alen = max(0.05, v_val * 0.9)
            p1 = Point(x=x + alen * math.cos(yaw), y=y + alen * math.sin(yaw), z=0.22 + 0.04 * cid)
            arrow.points = [p0, p1]
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.08, 0.16, 0.18
            arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = rgba
            arr.markers.append(arrow)

            # 悬浮速度标签
            txt = Marker()
            txt.header.stamp = now
            txt.header.frame_id = "map"
            txt.ns = "cars"
            txt.id = cid * 10 + 2
            txt.type = Marker.TEXT_VIEW_FACING
            txt.pose.position.x, txt.pose.position.y, txt.pose.position.z = x, y, z_txt
            txt.scale.z = 0.30
            txt.color.r, txt.color.g, txt.color.b, txt.color.a = rgba[0], rgba[1], rgba[2], 1.0
            txt.text = f"{label}: {v_val:.2f} m/s"
            arr.markers.append(txt)

        self.cars_pub.publish(arr)
        if self.s_smooth >= total_s - 0.02 and self.v_smooth < 0.02 and self.s_raw >= total_s:
            self.race_active = False


def main():
    rclpy.init()
    node = TrajRvizBridge()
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
