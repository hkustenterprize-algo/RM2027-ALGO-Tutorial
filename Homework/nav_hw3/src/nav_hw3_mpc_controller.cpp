#include "nav_hw3_mpc_controller/nav_hw3_mpc_controller.hpp"

#include <Eigen/Geometry>
#include <Eigen/src/Core/Matrix.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <rclcpp/logger.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/parameter_value.hpp>
#include <stdexcept>
#include <utility>
#include <vector>

#include "nav2_core/controller_exceptions.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav_hw3_mpc_controller/mpc_solver.hpp"
#include "nav_msgs/msg/path.hpp"

namespace nav_hw3_mpc_controller {

namespace {

constexpr double kPi = 3.14159265358979323846;

double normalizeAngle(double angle) {
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}

double yawFromQuaternion(const geometry_msgs::msg::Quaternion &quaternion) {
  const double norm =
      std::sqrt(quaternion.x * quaternion.x + quaternion.y * quaternion.y +
                quaternion.z * quaternion.z + quaternion.w * quaternion.w);
  if (norm < 1e-9) {
    return 0.0;
  }
  const double x = quaternion.x / norm;
  const double y = quaternion.y / norm;
  const double z = quaternion.z / norm;
  const double w = quaternion.w / norm;
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

} // namespace

void MpcController::configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) {
  node_ = parent;
  tf_ = std::move(tf);
  costmap_ros_ = std::move(costmap_ros);
  plugin_name_ = std::move(name);

  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("Failed to lock the parent lifecycle node");
  }
  logger_ = node->get_logger();
  clock_ = node->get_clock();

  // ==========================================================================
  // TODO(学生) 任务 2：在插件中声明并读取配置参数。
  //
  // 在 config/nav_hw3.yaml 的 controller_server -> FollowPath 下配置本插件，
  // 并在 configure() 里用 nav2_util::declare_parameter_if_not_declared()
  // 声明参数，再用 node->get_parameter().as_int()/as_double() 读到 config_。
  // 参数名都以 plugin_name_ + "." 开头，例如 plugin_name_ + ".horizon"。
  //
  // 需要声明/读取的参数（MpcConfig 中已有同名字段）：
  //   horizon (int)                  预测步数 N
  //   dt (double)                    模型采样周期 [s]
  //   desired_linear_vel (double)    参考路径上的期望线速度 [m/s]
  //   max_linear_velocity (double)   线速度上限 [m/s]
  //   max_angular_velocity (double)  角速度上限 [rad/s]
  //   max_linear_acceleration (double)   线加速度上限 [m/s^2]
  //   max_angular_acceleration (double)  角加速度上限 [rad/s^2]
  //   q_x, q_y, q_theta, q_vx, q_vy, q_omega   状态跟踪权重
  //   r_ax, r_ay, r_alpha                       控制（加速度）权重
  //
  // 提示：先 declare_parameter_if_not_declared(..., 默认值)，再 get_parameter；
  // MpcConfig 里的默认值只是一份可以运行的起点，请按仿真器速度限制和
  // 轨迹跟踪效果调整。参数声明/读取完成后，下面的校验和 solver_ 构造会
  // 使用 config_。
  // ==========================================================================
  nav2_util::declare_parameter_if_not_declared(node, "FollowPath.horizon",
                                               rclcpp::ParameterValue(20));
  nav2_util::declare_parameter_if_not_declared(node, "FollowPath.dt",
                                               rclcpp::ParameterValue(0.1));
  nav2_util::declare_parameter_if_not_declared(
      node, "FollowPath.desired_linear_vel", rclcpp::ParameterValue(0.6));
  nav2_util::declare_parameter_if_not_declared(
      node, "FollowPath.max_linear_velocity", rclcpp::ParameterValue(0.9));
  nav2_util::declare_parameter_if_not_declared(
      node, "FollowPath.max_angular_velocity", rclcpp::ParameterValue(1.5));
  nav2_util::declare_parameter_if_not_declared(
      node, "FollowPath.max_linear_acceleration", rclcpp::ParameterValue(1.5));
  nav2_util::declare_parameter_if_not_declared(
      node, "FollowPath.max_angular_acceleration", rclcpp::ParameterValue(3.0));
  nav2_util::declare_parameter_if_not_declared(node, "FollowPath.q_x",
                                               rclcpp::ParameterValue(25.0));
  nav2_util::declare_parameter_if_not_declared(node, "FollowPath.q_y",
                                               rclcpp::ParameterValue(25.0));
  nav2_util::declare_parameter_if_not_declared(node, "FollowPath.q_theta",
                                               rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(node, "FollowPath.q_vx",
                                               rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(node, "FollowPath.q_vy",
                                               rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(node, "FollowPath.q_omega",
                                               rclcpp::ParameterValue(0.1));
  nav2_util::declare_parameter_if_not_declared(node, "FollowPath.r_ax",
                                               rclcpp::ParameterValue(0.05));
  nav2_util::declare_parameter_if_not_declared(node, "FollowPath.r_ay",
                                               rclcpp::ParameterValue(0.05));
  nav2_util::declare_parameter_if_not_declared(node, "FollowPath.r_alpha",
                                               rclcpp::ParameterValue(0.05));

  config_.horizon = node->get_parameter("FollowPath.horizon").as_int();
  config_.dt = node->get_parameter("FollowPath.dt").as_double();
  config_.max_linear_velocity =
      node->get_parameter("FollowPath.max_linear_velocity").as_double();
  config_.max_angular_velocity =
      node->get_parameter("FollowPath.max_angular_velocity").as_double();
  config_.max_linear_acceleration =
      node->get_parameter("FollowPath.max_linear_acceleration").as_double();
  config_.max_angular_acceleration =
      node->get_parameter("FollowPath.max_angular_acceleration").as_double();
  config_.q_x = node->get_parameter("FollowPath.q_x").as_double();
  config_.q_y = node->get_parameter("FollowPath.q_y").as_double();
  config_.q_theta = node->get_parameter("FollowPath.q_theta").as_double();
  config_.q_vx = node->get_parameter("FollowPath.q_vx").as_double();
  config_.q_vy = node->get_parameter("FollowPath.q_vy").as_double();
  config_.q_omega = node->get_parameter("FollowPath.q_omega").as_double();
  config_.r_ax = node->get_parameter("FollowPath.r_ax").as_double();
  config_.r_ay = node->get_parameter("FollowPath.r_ay").as_double();
  config_.r_alpha = node->get_parameter("FollowPath.r_alpha").as_double();

  if (config_.horizon < 1) {
    throw std::runtime_error("MPC horizon must be at least 1");
  }
  if (config_.dt <= 0.0) {
    throw std::runtime_error("MPC dt must be positive");
  }
  if (config_.max_linear_velocity <= 0.0 ||
      config_.max_angular_velocity <= 0.0 ||
      config_.max_linear_acceleration <= 0.0 ||
      config_.max_angular_acceleration <= 0.0) {
    throw std::runtime_error(
        "MPC velocity and acceleration limits must be positive");
  }
  if (config_.q_x < 0.0 || config_.q_y < 0.0 || config_.q_theta < 0.0 ||
      config_.q_vx < 0.0 || config_.q_vy < 0.0 || config_.q_omega < 0.0 ||
      config_.r_ax < 0.0 || config_.r_ay < 0.0 || config_.r_alpha < 0.0) {
    throw std::runtime_error("MPC weights must be non-negative");
  }

  config_.desired_linear_vel =
      std::clamp(config_.desired_linear_vel, 0.0, config_.max_linear_velocity);
  base_desired_linear_vel_ = config_.desired_linear_vel;
  solver_ = std::make_unique<MpcSolver>(config_);

  RCLCPP_INFO(
      logger_,
      "MPC controller '%s' configured: horizon=%d dt=%.2f desired_vel=%.2f "
      "v_max=%.2f omega_max=%.2f a_max=%.2f alpha_max=%.2f",
      plugin_name_.c_str(), config_.horizon, config_.dt,
      config_.desired_linear_vel, config_.max_linear_velocity,
      config_.max_angular_velocity, config_.max_linear_acceleration,
      config_.max_angular_acceleration);
}

void MpcController::cleanup() {
  solver_.reset();
  path_.poses.clear();
}

void MpcController::activate() {}

void MpcController::deactivate() {}

void MpcController::setPlan(const nav_msgs::msg::Path &path) {
  // ==========================================================================
  // TODO(学生) 任务 3：实现 Nav2 的 setPlan() 接口。
  //
  // controller_server 收到 FollowPath goal 后会把路径交给这里保存，随后在
  // computeVelocityCommands() 中反复使用。请保存 path 到 path_；路径为空时
  // 打印警告并清空旧路径。路径和机器人位姿都使用 map 坐标系。
  // ==========================================================================
  if (path.poses.empty()) {
    RCLCPP_WARN(node_.lock()->get_logger(), "Path is empty");
    path_.poses.clear();
  } else
    path_ = path;
}

geometry_msgs::msg::TwistStamped MpcController::computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped &pose,
    const geometry_msgs::msg::Twist &velocity,
    nav2_core::GoalChecker *goal_checker) {
  (void)goal_checker;
  // ==========================================================================
  // TODO(学生) 任务 4：实现 Nav2 的 computeVelocityCommands() 接口。
  //
  // controller_server 每个控制周期都会调用本函数。建议步骤：
  //   1. 检查路径和 solver_；没有路径或没有配置 solver 时抛出
  //      nav2_core::InvalidPath / nav2_core::NoValidControl。
  //   2. 由 pose.pose.orientation 取出 yaw，把位姿和 velocity 组成状态向量。
  //      注意 Nav2 传入的 velocity 在机器人 body 系，而 MPC 模型的状态
  //      使用世界系速度：
  //        v_x^W =  cos(yaw) * v_x - sin(yaw) * v_y
  //        v_y^W =  sin(yaw) * v_x + cos(yaw) * v_y
  //   3. 调用 buildReference() 得到参考状态/控制序列（脚手架已实现）。
  //   4. 调用 solver_->solve() 求解，得到世界系速度指令 command_world。
  //   5. 把世界系速度转回 body 系（上面公式的逆变换），填入
  //      geometry_msgs::msg::TwistStamped 并返回。header.frame_id 可以用
  //      costmap_ros_->getBaseFrameID()，header.stamp 用 clock_->now()。
  // ==========================================================================

  if (path_.poses.empty())
    throw nav2_core::InvalidPath("invalid path");
  if (solver_ == nullptr)
    throw nav2_core::NoValidControl("no valid control solver");
  // 占位实现：先返回零速度，保证 controller_server 不会因为空实现崩溃。
  // 完成上面的步骤后删除下面的占位代码。

  double yaw = yawFromQuaternion(pose.pose.orientation);

  const double v_xW =
      std::cos(yaw) * velocity.linear.x - std::sin(yaw) * velocity.linear.y;
  const double v_yW =
      std::sin(yaw) * velocity.linear.x + std::cos(yaw) * velocity.linear.y;
  StateVector current_state;
  current_state(0) = pose.pose.position.x;
  current_state(1) = pose.pose.position.y;
  current_state(2) = yaw;
  current_state(3) = v_xW;
  current_state(4) = v_yW;
  current_state(5) = velocity.angular.z;

  std::vector<StateVector> reference_states;
  std::vector<ControlVector> reference_controls;
  buildReference(path_, current_state, reference_states, reference_controls);
  Eigen::Vector3d command_world;
  double solve_time = 0.0;
  solver_->solve(current_state, reference_states, reference_controls,
                 command_world, solve_time);

  const double v_xB =
      std::cos(yaw) * command_world.x() + std::sin(yaw) * command_world.y();
  const double v_yB =
      -std::sin(yaw) * command_world.x() + std::cos(yaw) * command_world.y();

  RCLCPP_INFO(node_.lock()->get_logger(),
              "yaw: %f; vx: %f; vy: %f; cvx: %f, cvy: %f; omega: %f", yaw, v_xW,
              v_yW, command_world.x(), command_world.y(), command_world.z());

  geometry_msgs::msg::TwistStamped command;
  command.header.stamp = clock_->now();
  command.header.frame_id = costmap_ros_->getBaseFrameID();
  command.twist.linear.x = v_xB;
  command.twist.linear.y = v_yB;
  command.twist.angular.z = command_world.z();
  return command;
}

void MpcController::setSpeedLimit(const double &speed_limit,
                                  const bool &percentage) {
  // ==========================================================================
  // TODO(学生) 任务 5：实现 Nav2 的 setSpeedLimit() 接口。
  //
  // percentage 为 true 时 speed_limit 是百分比（0-100），否则是绝对速度。
  // 请更新 config_.desired_linear_vel，并在 solver_ 存在时同步给 solver_
  // （solver_->setConfig(config_)）。不要超过 config_.max_linear_velocity。
  // ==========================================================================
  if (percentage)
    config_.desired_linear_vel =
        config_.max_linear_velocity * speed_limit / 100.0;
  else
    config_.desired_linear_vel =
        std::min(config_.max_linear_velocity, speed_limit);

  solver_->setConfig(config_);
}

bool MpcController::buildReference(
    const nav_msgs::msg::Path &path, const StateVector &current_state,
    std::vector<StateVector> &reference_states,
    std::vector<ControlVector> &reference_controls) const {
  const int horizon = config_.horizon;
  reference_states.clear();
  reference_controls.clear();

  if (path.poses.empty()) {
    return false;
  }

  // 去掉连续重复的路径点，保证弧长插值有定义。仿真器发布的是加密路径，
  // 但规划器路径中可能包含重复点。
  std::vector<Eigen::Vector2d> points;
  points.reserve(path.poses.size());
  for (const auto &pose : path.poses) {
    const Eigen::Vector2d point(pose.pose.position.x, pose.pose.position.y);
    if (points.empty() || (point - points.back()).norm() > 1e-6) {
      points.push_back(point);
    }
  }
  if (points.size() < 2) {
    // 单点路径：保持当前位姿并停车。
    const Eigen::Vector2d point =
        points.empty() ? Eigen::Vector2d::Zero() : points.front();
    for (int k = 0; k <= horizon; ++k) {
      StateVector reference = StateVector::Zero();
      reference << point.x(), point.y(), current_state(2), 0.0, 0.0, 0.0;
      reference_states.push_back(reference);
    }
    reference_controls.assign(static_cast<size_t>(horizon),
                              ControlVector::Zero());
    return true;
  }

  const size_t num_points = points.size();
  std::vector<double> arc_length(num_points, 0.0);
  std::vector<double> yaw(num_points, 0.0);
  for (size_t i = 1; i < num_points; ++i) {
    arc_length[i] = arc_length[i - 1] + (points[i] - points[i - 1]).norm();
  }
  for (size_t i = 0; i < num_points; ++i) {
    Eigen::Vector2d direction = Eigen::Vector2d::Zero();
    if (i == 0) {
      direction = points[1] - points[0];
    } else if (i + 1 == num_points) {
      direction = points[i] - points[i - 1];
    } else {
      direction = points[i + 1] - points[i - 1];
    }
    if (direction.norm() < 1e-9) {
      yaw[i] = (i == 0) ? 0.0 : yaw[i - 1];
    } else {
      yaw[i] = std::atan2(direction.y(), direction.x());
    }
  }
  // 对朝向序列解卷绕，避免插值和 QP 参考在 ±pi 分支处跳变 2*pi。
  for (size_t i = 1; i < num_points; ++i) {
    yaw[i] = yaw[i - 1] + normalizeAngle(yaw[i] - yaw[i - 1]);
  }

  // 把机器人投影到最近的路径线段上，得到起始弧长。这样即使路径比较稀疏，
  // 参考点也能连续移动。
  const double robot_x = current_state(0);
  const double robot_y = current_state(1);
  double best_distance_sq = std::numeric_limits<double>::infinity();
  double start_arc_length = 0.0;
  for (size_t i = 0; i + 1 < num_points; ++i) {
    const Eigen::Vector2d segment = points[i + 1] - points[i];
    const double segment_length_sq = segment.squaredNorm();
    double t = 0.0;
    if (segment_length_sq > 1e-12) {
      t = std::clamp(
          (Eigen::Vector2d(robot_x, robot_y) - points[i]).dot(segment) /
              segment_length_sq,
          0.0, 1.0);
    }
    const Eigen::Vector2d projection = points[i] + t * segment;
    const double distance_sq =
        (projection - Eigen::Vector2d(robot_x, robot_y)).squaredNorm();
    if (distance_sq < best_distance_sq) {
      best_distance_sq = distance_sq;
      start_arc_length =
          arc_length[i] + t * (arc_length[i + 1] - arc_length[i]);
    }
  }

  const double total_length = arc_length.back();
  auto sampleAt = [&](double s, double &x, double &y, double &theta) {
    if (s <= 0.0) {
      x = points.front().x();
      y = points.front().y();
      theta = yaw.front();
      return;
    }
    if (s >= total_length) {
      x = points.back().x();
      y = points.back().y();
      theta = yaw.back();
      return;
    }
    const auto it = std::upper_bound(arc_length.begin(), arc_length.end(), s);
    size_t index =
        static_cast<size_t>(std::distance(arc_length.begin(), it)) - 1;
    index = std::min(index, num_points - 2);
    const double segment_length = arc_length[index + 1] - arc_length[index];
    const double alpha = (segment_length > 1e-12)
                             ? (s - arc_length[index]) / segment_length
                             : 0.0;
    x = points[index].x() + alpha * (points[index + 1].x() - points[index].x());
    y = points[index].y() + alpha * (points[index + 1].y() - points[index].y());
    theta = yaw[index] + alpha * (yaw[index + 1] - yaw[index]);
  };

  // 平移路径的朝向序列，使最近点处的参考朝向与机器人当前朝向最接近。
  double start_x = 0.0;
  double start_y = 0.0;
  double start_yaw = 0.0;
  sampleAt(start_arc_length, start_x, start_y, start_yaw);
  const double yaw_offset =
      std::round((current_state(2) - start_yaw) / (2.0 * kPi)) * 2.0 * kPi;

  const double speed = config_.desired_linear_vel;
  reference_states.reserve(static_cast<size_t>(horizon + 1));
  reference_controls.assign(static_cast<size_t>(horizon),
                            ControlVector::Zero());
  for (int k = 0; k <= horizon; ++k) {
    const double s =
        std::min(total_length, start_arc_length + k * speed * config_.dt);
    double x = 0.0;
    double y = 0.0;
    double theta = 0.0;
    sampleAt(s, x, y, theta);

    StateVector reference = StateVector::Zero();
    reference(0) = x;
    reference(1) = y;
    reference(2) = theta + yaw_offset;
    if (s < total_length - 1e-6 && speed > 0.0) {
      reference(3) = speed * std::cos(theta);
      reference(4) = speed * std::sin(theta);
      reference(5) = 0.0;
    }
    reference_states.push_back(reference);
  }

  return true;
}

} // namespace nav_hw3_mpc_controller

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(nav_hw3_mpc_controller::MpcController,
                       nav2_core::Controller)
