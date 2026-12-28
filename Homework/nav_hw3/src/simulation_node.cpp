#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav2_msgs/action/follow_path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker_array.hpp>

namespace
{

constexpr double kPi = 3.14159265358979323846;

double normalizeAngle(double angle)
{
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}

geometry_msgs::msg::Quaternion yawToQuaternion(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(0.5 * yaw);
  q.w = std::cos(0.5 * yaw);
  return q;
}

struct Vec2
{
  double x = 0.0;
  double y = 0.0;
};

double cross(const Vec2 & a, const Vec2 & b, const Vec2 & c)
{
  return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

bool onSegment(const Vec2 & a, const Vec2 & b, const Vec2 & p)
{
  const double eps = 1e-9;
  return p.x >= std::min(a.x, b.x) - eps && p.x <= std::max(a.x, b.x) + eps &&
         p.y >= std::min(a.y, b.y) - eps && p.y <= std::max(a.y, b.y) + eps;
}

// 闭线段相交检测，包括端点接触和共线重叠。
bool segmentsIntersect(const Vec2 & a, const Vec2 & b, const Vec2 & c, const Vec2 & d)
{
  const double eps = 1e-9;
  const double o1 = cross(a, b, c);
  const double o2 = cross(a, b, d);
  const double o3 = cross(c, d, a);
  const double o4 = cross(c, d, b);

  const bool proper =
    ((o1 > eps && o2 < -eps) || (o1 < -eps && o2 > eps)) &&
    ((o3 > eps && o4 < -eps) || (o3 < -eps && o4 > eps));
  if (proper) {
    return true;
  }
  if (std::abs(o1) <= eps && onSegment(a, b, c)) {
    return true;
  }
  if (std::abs(o2) <= eps && onSegment(a, b, d)) {
    return true;
  }
  if (std::abs(o3) <= eps && onSegment(c, d, a)) {
    return true;
  }
  if (std::abs(o4) <= eps && onSegment(c, d, b)) {
    return true;
  }
  return false;
}

}  // 匿名命名空间

class SimulationNode : public rclcpp::Node
{
public:
  using FollowPath = nav2_msgs::action::FollowPath;
  using GoalHandleFollowPath = rclcpp_action::ClientGoalHandle<FollowPath>;

  SimulationNode()
  : Node("simulation_node")
  {
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");

    update_rate_ = declare_parameter<double>("update_rate", 100.0);
    max_linear_speed_ = declare_parameter<double>("max_linear_speed", 1.5);
    max_angular_speed_ = declare_parameter<double>("max_angular_speed", 2.0);
    control_delay_ = declare_parameter<double>("control_delay", 0.1);
    cmd_vel_timeout_ = declare_parameter<double>("cmd_vel_timeout", 0.5);
    robot_radius_ = declare_parameter<double>("robot_radius", 0.20);
    initial_pose_ = declare_parameter<std::vector<double>>("initial_pose", {0.0, 0.0, 0.0});

    const int seed = declare_parameter<int>("seed", 7);
    path_waypoints_ = declare_parameter<int>("path_waypoints", 8);
    path_step_min_ = declare_parameter<double>("path_step_min", 1.0);
    path_step_max_ = declare_parameter<double>("path_step_max", 2.0);
    path_turn_max_ = declare_parameter<double>("path_turn_max", 1.0);
    path_bounds_ = declare_parameter<double>("path_bounds", 12.0);
    path_resolution_ = declare_parameter<double>("path_resolution", 0.1);
    goal_retry_delay_ = declare_parameter<double>("goal_retry_delay", 0.5);

    if (initial_pose_.size() < 3) {
      throw std::runtime_error("initial_pose must be [x, y, yaw]");
    }
    if (update_rate_ <= 0.0) {
      throw std::runtime_error("update_rate must be positive");
    }
    if (max_linear_speed_ <= 0.0 || max_angular_speed_ <= 0.0) {
      throw std::runtime_error("speed limits must be positive");
    }
    if (control_delay_ < 0.0 || cmd_vel_timeout_ <= 0.0) {
      throw std::runtime_error("control_delay must be >= 0 and cmd_vel_timeout > 0");
    }
    if (robot_radius_ <= 0.0) {
      throw std::runtime_error("robot_radius must be positive");
    }
    if (path_waypoints_ < 1 || path_step_min_ <= 0.0 ||
      path_step_max_ < path_step_min_ || path_turn_max_ < 0.0 ||
      path_bounds_ <= 0.0 || path_resolution_ <= 0.0)
    {
      throw std::runtime_error("Invalid random path parameters");
    }
    rng_.seed(static_cast<std::mt19937::result_type>(seed));

    pose_.x = initial_pose_[0];
    pose_.y = initial_pose_[1];
    pose_.yaw = normalizeAngle(initial_pose_[2]);

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 20);
    ground_truth_pub_ =
      create_publisher<geometry_msgs::msg::PoseStamped>("ground_truth/pose", 20);
    path_marker_pub_ =
      create_publisher<visualization_msgs::msg::MarkerArray>("simulation/path", 5);
    trajectory_marker_pub_ =
      create_publisher<visualization_msgs::msg::MarkerArray>("simulation/trajectory", 5);
    robot_marker_pub_ =
      create_publisher<visualization_msgs::msg::MarkerArray>("simulation/robot", 20);

    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, std::bind(&SimulationNode::onCmdVel, this, std::placeholders::_1));
    (void)cmd_vel_sub_;

    follow_path_client_ = rclcpp_action::create_client<FollowPath>(this, "follow_path");

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    static_tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
    publishStaticTransform();

    last_update_time_ = now();
    last_marker_time_ = last_update_time_;
    publishState(last_update_time_, 0.0, 0.0, 0.0);
    publishPathMarker();
    publishTrajectoryMarker();

    update_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / update_rate_),
      std::bind(&SimulationNode::onUpdate, this));
    goal_timer_ = create_wall_timer(
      std::chrono::milliseconds(200),
      std::bind(&SimulationNode::onGoalTimer, this));

    RCLCPP_INFO(
      get_logger(),
      "Simulation: update %.1f Hz, velocity limits v=%.2f m/s omega=%.2f rad/s, "
      "control delay %.3f s, cmd_vel timeout %.2f s",
      update_rate_, max_linear_speed_, max_angular_speed_, control_delay_, cmd_vel_timeout_);
    RCLCPP_INFO(
      get_logger(),
      "Random paths: %d waypoints of %.2f-%.2f m, turn <= %.2f rad, bounds +/-%.2f m, "
      "resolution %.2f m",
      path_waypoints_, path_step_min_, path_step_max_, path_turn_max_, path_bounds_,
      path_resolution_);
    RCLCPP_INFO(
      get_logger(),
      "Waiting for the standalone Nav2 controller server on action /follow_path");
  }

private:
  struct Pose2D
  {
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
  };

  struct QueuedCommand
  {
    rclcpp::Time apply_time;
    double vx = 0.0;
    double vy = 0.0;
    double wz = 0.0;
  };

  void onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->linear.y) ||
      !std::isfinite(msg->angular.z))
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Ignoring non-finite velocity command");
      return;
    }

    const double vx = std::clamp(msg->linear.x, -max_linear_speed_, max_linear_speed_);
    const double vy = std::clamp(msg->linear.y, -max_linear_speed_, max_linear_speed_);
    const double wz = std::clamp(msg->angular.z, -max_angular_speed_, max_angular_speed_);

    const rclcpp::Time stamp = now();
    last_cmd_receive_time_ = stamp;

    if (control_delay_ > 0.0) {
      QueuedCommand command;
      command.apply_time = stamp + rclcpp::Duration::from_seconds(control_delay_);
      command.vx = vx;
      command.vy = vy;
      command.wz = wz;
      pending_commands_.push_back(command);
    } else {
      active_vx_ = vx;
      active_vy_ = vy;
      active_wz_ = wz;
    }
  }

  bool generateRandomPath(
    const Pose2D & start, nav_msgs::msg::Path & path)
  {
    std::uniform_real_distribution<double> angle_distribution(-kPi, kPi);
    std::uniform_real_distribution<double> turn_distribution(-path_turn_max_, path_turn_max_);
    std::uniform_real_distribution<double> length_distribution(path_step_min_, path_step_max_);

    for (int attempt = 0; attempt < 200; ++attempt) {
      std::vector<Vec2> waypoints;
      waypoints.push_back({start.x, start.y});
      double heading = angle_distribution(rng_);
      bool success = true;

      for (int i = 0; i < path_waypoints_; ++i) {
        bool segment_found = false;
        for (int try_index = 0; try_index < 100; ++try_index) {
          if (i > 0) {
            heading = normalizeAngle(heading + turn_distribution(rng_));
          } else {
            // 第一段可以从任意方向出发，这样机器人即使从边界附近起步，
            // 路径生成器也能继续工作。
            heading = angle_distribution(rng_);
          }
          const double length = length_distribution(rng_);
          const Vec2 previous = waypoints.back();
          const Vec2 candidate{
            previous.x + length * std::cos(heading),
            previous.y + length * std::sin(heading)};
          if (std::abs(candidate.x) > path_bounds_ ||
            std::abs(candidate.y) > path_bounds_)
          {
            continue;
          }
          if (std::hypot(candidate.x - previous.x, candidate.y - previous.y) < 1e-6) {
            continue;
          }

          bool intersects = false;
          // 跳过最后一条已有线段：新线段允许与它共享起点。
          for (size_t k = 0; k + 2 < waypoints.size(); ++k) {
            if (segmentsIntersect(waypoints[k], waypoints[k + 1], previous, candidate)) {
              intersects = true;
              break;
            }
          }
          if (intersects) {
            continue;
          }
          waypoints.push_back(candidate);
          segment_found = true;
          break;
        }
        if (!segment_found) {
          success = false;
          break;
        }
      }

      if (!success) {
        continue;
      }

      // 加密折线，让控制器收到间距较小的路径。
      // 生成的路径不会自交。
      path.poses.clear();
      path.header.frame_id = map_frame_;
      path.header.stamp = now();
      for (size_t i = 0; i + 1 < waypoints.size(); ++i) {
        const Vec2 a = waypoints[i];
        const Vec2 b = waypoints[i + 1];
        const double length = std::hypot(b.x - a.x, b.y - a.y);
        const int steps = std::max(1, static_cast<int>(std::ceil(length / path_resolution_)));
        const double yaw = std::atan2(b.y - a.y, b.x - a.x);
        for (int j = 0; j < steps; ++j) {
          const double alpha = static_cast<double>(j) / static_cast<double>(steps);
          geometry_msgs::msg::PoseStamped pose;
          pose.header = path.header;
          pose.pose.position.x = a.x + alpha * (b.x - a.x);
          pose.pose.position.y = a.y + alpha * (b.y - a.y);
          pose.pose.orientation = yawToQuaternion(yaw);
          path.poses.push_back(pose);
        }
      }
      geometry_msgs::msg::PoseStamped final_pose;
      final_pose.header = path.header;
      final_pose.pose.position.x = waypoints.back().x;
      final_pose.pose.position.y = waypoints.back().y;
      const Vec2 last_direction{
        waypoints.back().x - waypoints[waypoints.size() - 2].x,
        waypoints.back().y - waypoints[waypoints.size() - 2].y};
      final_pose.pose.orientation =
        yawToQuaternion(std::atan2(last_direction.y, last_direction.x));
      path.poses.push_back(final_pose);
      return true;
    }

    return false;
  }

  void onGoalTimer()
  {
    if (goal_in_flight_) {
      return;
    }
    const rclcpp::Time stamp = now();
    if (stamp < next_goal_time_) {
      return;
    }
    if (!follow_path_client_->action_server_is_ready()) {
      return;
    }

    nav_msgs::msg::Path new_path;
    if (!generateRandomPath(pose_, new_path)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Could not generate a self-intersection-free random path; retrying");
      next_goal_time_ = stamp + rclcpp::Duration::from_seconds(goal_retry_delay_);
      return;
    }

    current_path_ = new_path;
    trajectory_points_.clear();
    publishPathMarker();
    publishTrajectoryMarker();

    FollowPath::Goal goal;
    goal.path = new_path;

    rclcpp_action::Client<FollowPath>::SendGoalOptions options;
    options.goal_response_callback =
      [this](GoalHandleFollowPath::SharedPtr goal_handle) {
        if (!goal_handle) {
          RCLCPP_WARN(
            get_logger(), "The controller server rejected the FollowPath goal");
          goal_in_flight_ = false;
          next_goal_time_ = now() + rclcpp::Duration::from_seconds(goal_retry_delay_);
        } else {
          RCLCPP_INFO(
            get_logger(), "Sent a random path with %zu poses to the controller server",
            current_path_.poses.size());
        }
      };
    options.result_callback =
      [this](const GoalHandleFollowPath::WrappedResult & result) {
        goal_in_flight_ = false;
        next_goal_time_ = now() + rclcpp::Duration::from_seconds(goal_retry_delay_);
        // 跟踪 action 结束时立即停车，否则最后一条速度指令会让机器人
        // 一直运动到指令超时。
        pending_commands_.clear();
        active_vx_ = 0.0;
        active_vy_ = 0.0;
        active_wz_ = 0.0;
        last_cmd_receive_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
          RCLCPP_INFO(get_logger(), "Path completed; the next random path will follow");
        } else {
          const uint16_t error_code = result.result ? result.result->error_code : 0;
          RCLCPP_WARN(
            get_logger(), "Path tracking ended with result code %d, error code %u",
            static_cast<int>(result.code), static_cast<unsigned int>(error_code));
        }
      };

    goal_in_flight_ = true;
    follow_path_client_->async_send_goal(goal, options);
  }

  void onUpdate()
  {
    const rclcpp::Time stamp = now();
    double dt = (stamp - last_update_time_).seconds();
    last_update_time_ = stamp;
    if (dt <= 0.0) {
      return;
    }
    dt = std::min(dt, 0.2);

    // 按照配置的控制延迟执行指令。如果同一控制周期内有多个指令到期，
    // 使用最新的那一条。
    while (!pending_commands_.empty() && pending_commands_.front().apply_time <= stamp) {
      active_vx_ = pending_commands_.front().vx;
      active_vy_ = pending_commands_.front().vy;
      active_wz_ = pending_commands_.front().wz;
      pending_commands_.pop_front();
    }

    const bool command_is_fresh =
      last_cmd_receive_time_.nanoseconds() > 0 &&
      (stamp - last_cmd_receive_time_).seconds() <= cmd_vel_timeout_;
    if (!command_is_fresh) {
      active_vx_ = 0.0;
      active_vy_ = 0.0;
      active_wz_ = 0.0;
    }

    const double old_x = pose_.x;
    const double old_y = pose_.y;
    const double old_yaw = pose_.yaw;

    const double new_yaw = normalizeAngle(old_yaw + active_wz_ * dt);
    const double mid_yaw = old_yaw + 0.5 * active_wz_ * dt;
    pose_.x += (active_vx_ * std::cos(mid_yaw) - active_vy_ * std::sin(mid_yaw)) * dt;
    pose_.y += (active_vx_ * std::sin(mid_yaw) + active_vy_ * std::cos(mid_yaw)) * dt;
    pose_.yaw = new_yaw;

    const double actual_dx = pose_.x - old_x;
    const double actual_dy = pose_.y - old_y;
    const double actual_vx =
      (actual_dx * std::cos(mid_yaw) + actual_dy * std::sin(mid_yaw)) / dt;
    const double actual_vy =
      (-actual_dx * std::sin(mid_yaw) + actual_dy * std::cos(mid_yaw)) / dt;
    const double actual_wz = normalizeAngle(pose_.yaw - old_yaw) / dt;

    if (trajectory_points_.empty() ||
      std::hypot(pose_.x - trajectory_points_.back().x,
      pose_.y - trajectory_points_.back().y) > 0.02)
    {
      trajectory_points_.push_back({pose_.x, pose_.y});
      if (trajectory_points_.size() > 5000) {
        trajectory_points_.erase(trajectory_points_.begin());
      }
    }

    publishState(stamp, actual_vx, actual_vy, actual_wz);

    if ((stamp - last_marker_time_).seconds() >= 0.05) {
      publishPathMarker();
      publishTrajectoryMarker();
      last_marker_time_ = stamp;
    }
  }

  void publishStaticTransform()
  {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = now();
    transform.header.frame_id = map_frame_;
    transform.child_frame_id = odom_frame_;
    transform.transform.translation.x = 0.0;
    transform.transform.translation.y = 0.0;
    transform.transform.translation.z = 0.0;
    transform.transform.rotation.w = 1.0;
    static_tf_broadcaster_->sendTransform(transform);
  }

  void publishState(const rclcpp::Time & stamp, double vx, double vy, double wz)
  {
    const geometry_msgs::msg::Quaternion orientation = yawToQuaternion(pose_.yaw);

    geometry_msgs::msg::TransformStamped odom_transform;
    odom_transform.header.stamp = stamp;
    odom_transform.header.frame_id = odom_frame_;
    odom_transform.child_frame_id = base_frame_;
    odom_transform.transform.translation.x = pose_.x;
    odom_transform.transform.translation.y = pose_.y;
    odom_transform.transform.translation.z = 0.0;
    odom_transform.transform.rotation = orientation;
    tf_broadcaster_->sendTransform(odom_transform);

    nav_msgs::msg::Odometry odometry;
    odometry.header.stamp = stamp;
    odometry.header.frame_id = odom_frame_;
    odometry.child_frame_id = base_frame_;
    odometry.pose.pose.position.x = pose_.x;
    odometry.pose.pose.position.y = pose_.y;
    odometry.pose.pose.position.z = 0.0;
    odometry.pose.pose.orientation = orientation;
    odometry.twist.twist.linear.x = vx;
    odometry.twist.twist.linear.y = vy;
    odometry.twist.twist.angular.z = wz;
    for (size_t i = 0; i < 36; ++i) {
      odometry.pose.covariance[i] = 0.0;
      odometry.twist.covariance[i] = 0.0;
    }
    odometry.pose.covariance[0] = 1e-6;
    odometry.pose.covariance[7] = 1e-6;
    odometry.pose.covariance[35] = 1e-6;
    odometry.twist.covariance[0] = 1e-6;
    odometry.twist.covariance[7] = 1e-6;
    odometry.twist.covariance[35] = 1e-6;
    odom_pub_->publish(odometry);

    geometry_msgs::msg::PoseStamped ground_truth;
    ground_truth.header.stamp = stamp;
    ground_truth.header.frame_id = map_frame_;
    ground_truth.pose = odometry.pose.pose;
    ground_truth_pub_->publish(ground_truth);

    publishRobotMarker(stamp, orientation);
  }

  void publishRobotMarker(
    const rclcpp::Time & stamp,
    const geometry_msgs::msg::Quaternion & orientation)
  {
    visualization_msgs::msg::MarkerArray markers;

    visualization_msgs::msg::Marker body;
    body.header.stamp = stamp;
    body.header.frame_id = map_frame_;
    body.ns = "robot";
    body.id = 0;
    body.type = visualization_msgs::msg::Marker::CYLINDER;
    body.action = visualization_msgs::msg::Marker::ADD;
    body.pose.position.x = pose_.x;
    body.pose.position.y = pose_.y;
    body.pose.position.z = 0.05;
    body.pose.orientation = orientation;
    body.scale.x = 2.0 * robot_radius_;
    body.scale.y = 2.0 * robot_radius_;
    body.scale.z = 0.1;
    body.color.r = 0.1F;
    body.color.g = 0.5F;
    body.color.b = 1.0F;
    body.color.a = 0.85F;
    markers.markers.push_back(body);

    visualization_msgs::msg::Marker heading;
    heading.header.stamp = stamp;
    heading.header.frame_id = map_frame_;
    heading.ns = "robot";
    heading.id = 1;
    heading.type = visualization_msgs::msg::Marker::ARROW;
    heading.action = visualization_msgs::msg::Marker::ADD;
    heading.pose.position.x = pose_.x;
    heading.pose.position.y = pose_.y;
    heading.pose.position.z = 0.15;
    heading.pose.orientation = orientation;
    heading.scale.x = std::max(0.5, 1.5 * robot_radius_);
    heading.scale.y = 0.08;
    heading.scale.z = 0.08;
    heading.color.r = 0.1F;
    heading.color.g = 0.9F;
    heading.color.b = 0.2F;
    heading.color.a = 1.0F;
    markers.markers.push_back(heading);

    robot_marker_pub_->publish(markers);
  }

  void publishPathMarker()
  {
    visualization_msgs::msg::MarkerArray markers;

    visualization_msgs::msg::Marker path_line;
    path_line.header.stamp = now();
    path_line.header.frame_id = map_frame_;
    path_line.ns = "reference_path";
    path_line.id = 0;
    path_line.type = visualization_msgs::msg::Marker::LINE_STRIP;
    path_line.action =
      current_path_.poses.empty() ? visualization_msgs::msg::Marker::DELETE :
      visualization_msgs::msg::Marker::ADD;
    path_line.pose.orientation.w = 1.0;
    path_line.scale.x = 0.04;
    path_line.color.r = 0.1F;
    path_line.color.g = 0.9F;
    path_line.color.b = 0.2F;
    path_line.color.a = 0.9F;
    for (const auto & pose : current_path_.poses) {
      geometry_msgs::msg::Point point;
      point.x = pose.pose.position.x;
      point.y = pose.pose.position.y;
      point.z = 0.02;
      path_line.points.push_back(point);
    }
    markers.markers.push_back(path_line);

    if (!current_path_.poses.empty()) {
      visualization_msgs::msg::Marker goal;
      goal.header.stamp = path_line.header.stamp;
      goal.header.frame_id = map_frame_;
      goal.ns = "reference_path";
      goal.id = 1;
      goal.type = visualization_msgs::msg::Marker::SPHERE;
      goal.action = visualization_msgs::msg::Marker::ADD;
      goal.pose.position.x = current_path_.poses.back().pose.position.x;
      goal.pose.position.y = current_path_.poses.back().pose.position.y;
      goal.pose.position.z = 0.05;
      goal.pose.orientation.w = 1.0;
      goal.scale.x = 0.16;
      goal.scale.y = 0.16;
      goal.scale.z = 0.16;
      goal.color.r = 0.9F;
      goal.color.g = 0.1F;
      goal.color.b = 0.1F;
      goal.color.a = 1.0F;
      markers.markers.push_back(goal);
    }

    path_marker_pub_->publish(markers);
  }

  void publishTrajectoryMarker()
  {
    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker trajectory;
    trajectory.header.stamp = now();
    trajectory.header.frame_id = map_frame_;
    trajectory.ns = "traversed_trajectory";
    trajectory.id = 0;
    trajectory.type = visualization_msgs::msg::Marker::LINE_STRIP;
    trajectory.action =
      trajectory_points_.empty() ? visualization_msgs::msg::Marker::DELETE :
      visualization_msgs::msg::Marker::ADD;
    trajectory.pose.orientation.w = 1.0;
    trajectory.scale.x = 0.035;
    trajectory.color.r = 1.0F;
    trajectory.color.g = 0.45F;
    trajectory.color.b = 0.05F;
    trajectory.color.a = 0.9F;
    for (const auto & point : trajectory_points_) {
      geometry_msgs::msg::Point marker_point;
      marker_point.x = point.x;
      marker_point.y = point.y;
      marker_point.z = 0.03;
      trajectory.points.push_back(marker_point);
    }
    markers.markers.push_back(trajectory);
    trajectory_marker_pub_->publish(markers);
  }

  std::string map_frame_ = "map";
  std::string odom_frame_ = "odom";
  std::string base_frame_ = "base_link";

  double update_rate_ = 100.0;
  double max_linear_speed_ = 1.5;
  double max_angular_speed_ = 2.0;
  double control_delay_ = 0.1;
  double cmd_vel_timeout_ = 0.5;
  double robot_radius_ = 0.20;
  std::vector<double> initial_pose_;

  int path_waypoints_ = 8;
  double path_step_min_ = 1.0;
  double path_step_max_ = 2.0;
  double path_turn_max_ = 1.0;
  double path_bounds_ = 12.0;
  double path_resolution_ = 0.1;
  double goal_retry_delay_ = 0.5;

  Pose2D pose_;
  std::mt19937 rng_;

  std::deque<QueuedCommand> pending_commands_;
  double active_vx_ = 0.0;
  double active_vy_ = 0.0;
  double active_wz_ = 0.0;
  rclcpp::Time last_cmd_receive_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_update_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_marker_time_{0, 0, RCL_ROS_TIME};

  nav_msgs::msg::Path current_path_;
  std::vector<Vec2> trajectory_points_;
  bool goal_in_flight_ = false;
  rclcpp::Time next_goal_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr ground_truth_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr path_marker_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr trajectory_marker_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr robot_marker_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp_action::Client<FollowPath>::SharedPtr follow_path_client_;
  rclcpp::TimerBase::SharedPtr update_timer_;
  rclcpp::TimerBase::SharedPtr goal_timer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimulationNode>());
  rclcpp::shutdown();
  return 0;
}
