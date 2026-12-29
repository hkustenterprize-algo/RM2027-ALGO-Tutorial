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

#include <Eigen/Geometry>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker.hpp>

#include "nav_hw1_localization/map_utils.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;

double normalizeAngle(double angle) {
  while (angle > kPi)
    angle -= 2.0 * kPi;
  while (angle < -kPi)
    angle += 2.0 * kPi;
  return angle;
}

} // namespace

class SimulationNode : public rclcpp::Node {
public:
  SimulationNode() : Node("simulation_node") {
    const std::string default_map_file =
        ament_index_cpp::get_package_share_directory("nav_hw1_localization") +
        "/map/map.pgm";

    map_file_ =
        this->declare_parameter<std::string>("map_file", default_map_file);
    resolution_ = this->declare_parameter<double>("resolution", 0.05);
    origin_x_ = this->declare_parameter<double>("origin_x", -7.5);
    origin_y_ = this->declare_parameter<double>("origin_y", -0.5);
    wall_height_ = this->declare_parameter<double>("wall_height", 5.0);
    wall_sample_step_ =
        this->declare_parameter<double>("wall_sample_step", 0.2);
    sensor_height_ = this->declare_parameter<double>("sensor_height", 0.3);
    timer_period_ = this->declare_parameter<double>("timer_period", 1.0);
    scan_period_ = this->declare_parameter<double>("scan_period", 0.2);
    lidar_points_ = this->declare_parameter<int>("lidar_points", 400);
    warmup_period_ = this->declare_parameter<double>("warmup_period", 1.0);
    pose_std_xy_ = this->declare_parameter<double>("pose_std_xy", 0.25);
    pose_std_yaw_ = this->declare_parameter<double>("pose_std_yaw", 0.15);
    vertical_half_angle_deg_ =
        this->declare_parameter<double>("vertical_half_angle_deg", 30.0);
    max_range_ = this->declare_parameter<double>("max_range", 30.0);
    odom_period_ = this->declare_parameter<double>("odom_period", 0.01);
    odom_linear_noise_cov_ =
        this->declare_parameter<double>("odom_linear_noise_cov", 0.01);
    odom_angular_noise_cov_ =
        this->declare_parameter<double>("odom_angular_noise_cov", 0.0003);
    map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = this->declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ =
        this->declare_parameter<std::string>("base_frame", "base_link");
    initial_pose_ = this->declare_parameter<std::vector<double>>(
        "initial_pose", {0.0, 0.0, 0.0});
    const int seed = this->declare_parameter<int>("seed", 42);

    if (initial_pose_.size() < 3) {
      throw std::runtime_error("initial_pose must be [x, y, yaw]");
    }
    if (timer_period_ <= 0.0 || scan_period_ <= 0.0 || odom_period_ <= 0.0) {
      throw std::runtime_error(
          "timer_period, scan_period and odom_period must be positive");
    }
    if (warmup_period_ < 0.0) {
      throw std::runtime_error("warmup_period must not be negative");
    }
    if (odom_linear_noise_cov_ < 0.0 || odom_angular_noise_cov_ < 0.0) {
      throw std::runtime_error(
          "odometry noise covariance must be non-negative");
    }

    rng_.seed(static_cast<std::mt19937::result_type>(seed));
    if (seed == 0) {
      std::random_device device;
      rng_.seed(device());
    }

    accumulation_scans_ = std::max(
        1, static_cast<int>(std::lround(timer_period_ / scan_period_)));

    map_ = hw6::loadMapPGM(map_file_, resolution_, origin_x_, origin_y_);
    map_cloud_ = hw6::buildMapPointCloud(map_, wall_height_, wall_sample_step_);

    // 每个 5 Hz 消息使用同一组 400 条固定射线，避免随机换射线导致 GICP
    // 对应关系抖动。
    const double half_angle = vertical_half_angle_deg_ * kPi / 180.0;
    std::uniform_real_distribution<double> beam_azimuth(0.0, 2.0 * kPi);
    std::uniform_real_distribution<double> beam_elevation(-half_angle,
                                                          half_angle);
    beam_directions_.reserve(static_cast<size_t>(lidar_points_));
    for (int i = 0; i < lidar_points_; ++i) {
      beam_directions_.emplace_back(beam_azimuth(rng_), beam_elevation(rng_));
    }

    RCLCPP_INFO(get_logger(),
                "Loaded map %s: %dx%d cells, %.3f m/cell, origin=(%.2f, %.2f)",
                map_file_.c_str(), map_.width, map_.height, map_.resolution,
                map_.origin_x, map_.origin_y);
    RCLCPP_INFO(get_logger(), "Map point cloud has %zu points",
                map_cloud_->points.size());
    RCLCPP_INFO(get_logger(),
                "Simulation rates: waypoint %.1f Hz, raw lidar generation %.1f "
                "Hz (%d points), "
                "published accumulated lidar %.1f Hz (%d points), simulated "
                "odometry %.1f Hz, "
                "stationary warm-up %.1f s",
                1.0 / timer_period_, 1.0 / scan_period_, lidar_points_,
                1.0 / timer_period_, accumulation_scans_ * lidar_points_,
                1.0 / odom_period_, warmup_period_);

    auto static_qos =
        rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    map_pub_ =
        create_publisher<nav_msgs::msg::OccupancyGrid>("map", static_qos);
    map_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "map_cloud", static_qos);
    accumulated_scan_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
        "simulation/scan_accumulated", 10);
    odometry_pub_ = create_publisher<nav_msgs::msg::Odometry>("odometry", 10);
    marker_pub_ = create_publisher<visualization_msgs::msg::Marker>(
        "simulation/true_pose", static_qos);
    gt_path_pub_ = create_publisher<nav_msgs::msg::Path>("gt_path", 10);
    odom_path_pub_ = create_publisher<nav_msgs::msg::Path>("odom_path", 10);
    gt_path_.header.frame_id = map_frame_;
    odom_path_.header.frame_id = map_frame_;
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    setInitialPose();
    odometry_pose_ = pose_;
    last_odometry_time_ = now().seconds();
    if (warmup_period_ > 0.0) {
      startWarmup();
    } else {
      beginMotion();
    }
    publishMap();

    if (warmup_period_ > 0.0) {
      warmup_timer_ = create_wall_timer(
          std::chrono::duration<double>(warmup_period_), [this]() {
            warmup_timer_->cancel();
            beginMotion();
          });
    }
    scan_timer_ = create_wall_timer(std::chrono::duration<double>(scan_period_),
                                    [this]() { onScanTimer(); });
    odometry_timer_ =
        create_wall_timer(std::chrono::duration<double>(odom_period_),
                          [this]() { onOdometryTimer(); });
  }

private:
  struct Pose2D {
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
  };

  struct Motion {
    Pose2D pose;
    Eigen::Vector2d velocity_world = Eigen::Vector2d::Zero();
    Eigen::Vector2d acceleration_world = Eigen::Vector2d::Zero();
    double yaw_rate = 0.0;
  };

  struct Segment {
    double t0 = 0.0;
    double t1 = 1.0;
    Eigen::Vector2d p0 = Eigen::Vector2d::Zero();
    Eigen::Vector2d p1 = Eigen::Vector2d::Zero();
    Eigen::Vector2d v0 = Eigen::Vector2d::Zero();
    Eigen::Vector2d v1 = Eigen::Vector2d::Zero();
    double yaw0 = 0.0;
    double yaw1 = 0.0;
    double yaw_rate0 = 0.0;
    double yaw_rate1 = 0.0;
  };

  void setInitialPose() {
    pose_.x = initial_pose_[0];
    pose_.y = initial_pose_[1];
    pose_.yaw = normalizeAngle(initial_pose_[2]);

    if (map_.isFree(pose_.x, pose_.y)) {
      return;
    }

    RCLCPP_WARN(get_logger(),
                "Initial pose (%.2f, %.2f) is not in a free cell, moving it to "
                "the closest free cell",
                pose_.x, pose_.y);
    double best_distance = std::numeric_limits<double>::max();
    Pose2D best_pose = pose_;
    for (int row = 0; row < map_.height; ++row) {
      for (int col = 0; col < map_.width; ++col) {
        if (!map_.isFreeCell(col, row))
          continue;
        const Eigen::Vector2d center = map_.cellCenter(col, row);
        const double dx = center.x() - pose_.x;
        const double dy = center.y() - pose_.y;
        const double distance = dx * dx + dy * dy;
        if (distance < best_distance) {
          best_distance = distance;
          best_pose.x = center.x();
          best_pose.y = center.y();
        }
      }
    }
    pose_ = best_pose;
  }

  void startWarmup() {
    position_history_.clear();
    yaw_history_.clear();
    position_history_.push_back(Eigen::Vector2d(pose_.x, pose_.y));
    yaw_history_.push_back(pose_.yaw);

    segment_start_time_ = now().seconds();
    segment_end_time_ = segment_start_time_ + warmup_period_;
    current_segment_ = Segment{};
    current_segment_.t0 = segment_start_time_;
    current_segment_.t1 = segment_end_time_;
    current_segment_.p0 = Eigen::Vector2d(pose_.x, pose_.y);
    current_segment_.p1 = current_segment_.p0;
    current_segment_.v0 = Eigen::Vector2d::Zero();
    current_segment_.v1 = Eigen::Vector2d::Zero();
    current_segment_.yaw0 = pose_.yaw;
    current_segment_.yaw1 = pose_.yaw;
    current_segment_.yaw_rate0 = 0.0;
    current_segment_.yaw_rate1 = 0.0;

    updateCurrentPoseForMarker();
    RCLCPP_INFO(get_logger(),
                "Stationary warm-up for %.2f s: nodes can initialize before "
                "motion starts",
                warmup_period_);
  }

  void beginMotion() {
    segment_start_time_ = now().seconds();
    segment_end_time_ = segment_start_time_ + timer_period_;
    current_segment_ = makeSegment(segment_start_time_, segment_end_time_);
    updateCurrentPoseForMarker();
    RCLCPP_INFO(
        get_logger(),
        "Motion started at trajectory pose: x=%.3f m, y=%.3f m, yaw=%.3f rad",
        pose_.x, pose_.y, pose_.yaw);
    waypoint_timer_ =
        create_wall_timer(std::chrono::duration<double>(timer_period_),
                          [this]() { onWaypointTimer(); });
  }

  // 端点速度由最近 4 个路点做单边三次差分估计，段内用三次 Hermite 插值。
  // IMU 的真值加速度和角速度由这段轨迹的一阶、二阶导数得到。
  Eigen::Vector2d
  backwardDerivative(const std::deque<Eigen::Vector2d> &history) const {
    const size_t n = history.size();
    const double h = timer_period_;
    if (n <= 1)
      return Eigen::Vector2d::Zero();
    if (n == 2)
      return (history[n - 1] - history[n - 2]) / h;
    if (n == 3) {
      return (3.0 * history[n - 1] - 4.0 * history[n - 2] + history[n - 3]) /
             (2.0 * h);
    }
    return (11.0 * history[n - 1] - 18.0 * history[n - 2] +
            9.0 * history[n - 3] - 2.0 * history[n - 4]) /
           (6.0 * h);
  }

  double backwardDerivative(const std::deque<double> &history) const {
    const size_t n = history.size();
    const double h = timer_period_;
    if (n <= 1)
      return 0.0;
    if (n == 2)
      return (history[n - 1] - history[n - 2]) / h;
    if (n == 3) {
      return (3.0 * history[n - 1] - 4.0 * history[n - 2] + history[n - 3]) /
             (2.0 * h);
    }
    return (11.0 * history[n - 1] - 18.0 * history[n - 2] +
            9.0 * history[n - 3] - 2.0 * history[n - 4]) /
           (6.0 * h);
  }

  static Eigen::Vector2d hermite(double u, const Eigen::Vector2d &p0,
                                 const Eigen::Vector2d &p1,
                                 const Eigen::Vector2d &v0,
                                 const Eigen::Vector2d &v1, double T) {
    const double h00 = 2.0 * u * u * u - 3.0 * u * u + 1.0;
    const double h10 = u * u * u - 2.0 * u * u + u;
    const double h01 = -2.0 * u * u * u + 3.0 * u * u;
    const double h11 = u * u * u - u * u;
    return h00 * p0 + h10 * T * v0 + h01 * p1 + h11 * T * v1;
  }

  static Eigen::Vector2d hermiteDerivative(double u, const Eigen::Vector2d &p0,
                                           const Eigen::Vector2d &p1,
                                           const Eigen::Vector2d &v0,
                                           const Eigen::Vector2d &v1,
                                           double T) {
    const double d00 = 6.0 * u * u - 6.0 * u;
    const double d10 = 3.0 * u * u - 4.0 * u + 1.0;
    const double d01 = -6.0 * u * u + 6.0 * u;
    const double d11 = 3.0 * u * u - 2.0 * u;
    return (d00 * p0 + d10 * T * v0 + d01 * p1 + d11 * T * v1) / T;
  }

  static Eigen::Vector2d
  hermiteSecondDerivative(double u, const Eigen::Vector2d &p0,
                          const Eigen::Vector2d &p1, const Eigen::Vector2d &v0,
                          const Eigen::Vector2d &v1, double T) {
    const double dd00 = 12.0 * u - 6.0;
    const double dd10 = 6.0 * u - 4.0;
    const double dd01 = -12.0 * u + 6.0;
    const double dd11 = 6.0 * u - 2.0;
    return (dd00 * p0 + dd10 * T * v0 + dd01 * p1 + dd11 * T * v1) / (T * T);
  }

  static double scalarHermite(double u, double y0, double y1, double w0,
                              double w1, double T) {
    const double h00 = 2.0 * u * u * u - 3.0 * u * u + 1.0;
    const double h10 = u * u * u - 2.0 * u * u + u;
    const double h01 = -2.0 * u * u * u + 3.0 * u * u;
    const double h11 = u * u * u - u * u;
    return h00 * y0 + h10 * T * w0 + h01 * y1 + h11 * T * w1;
  }

  static double scalarHermiteDerivative(double u, double y0, double y1,
                                        double w0, double w1, double T) {
    const double d00 = 6.0 * u * u - 6.0 * u;
    const double d10 = 3.0 * u * u - 4.0 * u + 1.0;
    const double d01 = -6.0 * u * u + 6.0 * u;
    const double d11 = 3.0 * u * u - 2.0 * u;
    return (d00 * y0 + d10 * T * w0 + d01 * y1 + d11 * T * w1) / T;
  }

  Motion evaluateSegment(const Segment &s, double time) const {
    const double T = s.t1 - s.t0;
    const double u = std::clamp((time - s.t0) / T, 0.0, 1.0);
    Motion motion;
    motion.pose.x = hermite(u, s.p0, s.p1, s.v0, s.v1, T).x();
    motion.pose.y = hermite(u, s.p0, s.p1, s.v0, s.v1, T).y();
    motion.velocity_world = hermiteDerivative(u, s.p0, s.p1, s.v0, s.v1, T);
    motion.acceleration_world =
        hermiteSecondDerivative(u, s.p0, s.p1, s.v0, s.v1, T);
    motion.pose.yaw =
        scalarHermite(u, s.yaw0, s.yaw1, s.yaw_rate0, s.yaw_rate1, T);
    motion.yaw_rate =
        scalarHermiteDerivative(u, s.yaw0, s.yaw1, s.yaw_rate0, s.yaw_rate1, T);
    return motion;
  }

  Motion currentMotion() const {
    return evaluateSegment(current_segment_, now().seconds());
  }

  bool segmentIsFree(const Segment &s) const {
    for (int i = 0; i <= 20; ++i) {
      const double u = static_cast<double>(i) / 20.0;
      const Eigen::Vector2d p = hermite(u, s.p0, s.p1, s.v0, s.v1, s.t1 - s.t0);
      if (!map_.isFree(p.x(), p.y()))
        return false;
    }
    return true;
  }

  Segment makeSegment(double start_time, double end_time) {
    const Eigen::Vector2d current_position = position_history_.back();
    const double current_yaw = yaw_history_.back();
    const Eigen::Vector2d start_velocity =
        backwardDerivative(position_history_);
    const double start_yaw_rate = backwardDerivative(yaw_history_);

    std::normal_distribution<double> position_noise(0.0, pose_std_xy_);
    std::normal_distribution<double> yaw_noise(0.0, pose_std_yaw_);

    Segment segment;
    for (int attempt = 0; attempt < 200; ++attempt) {
      const Eigen::Vector2d candidate(
          current_position.x() + position_noise(rng_),
          current_position.y() + position_noise(rng_));
      if (!map_.isFree(candidate.x(), candidate.y()))
        continue;
      const double candidate_yaw = current_yaw + yaw_noise(rng_);

      auto extended_positions = position_history_;
      auto extended_yaws = yaw_history_;
      extended_positions.push_back(candidate);
      extended_yaws.push_back(candidate_yaw);
      while (extended_positions.size() > 4)
        extended_positions.pop_front();
      while (extended_yaws.size() > 4)
        extended_yaws.pop_front();

      segment.t0 = start_time;
      segment.t1 = end_time;
      segment.p0 = current_position;
      segment.p1 = candidate;
      segment.v0 = start_velocity;
      segment.v1 = backwardDerivative(extended_positions);
      segment.yaw0 = current_yaw;
      segment.yaw1 = candidate_yaw;
      segment.yaw_rate0 = start_yaw_rate;
      segment.yaw_rate1 = backwardDerivative(extended_yaws);

      if (!segmentIsFree(segment))
        continue;

      position_history_ = std::move(extended_positions);
      yaw_history_ = std::move(extended_yaws);
      return segment;
    }

    // 极端情况下退化为保持当前位置，避免仿真中断。
    RCLCPP_WARN(
        get_logger(),
        "Could not find a collision-free waypoint, keeping current pose");
    segment.t0 = start_time;
    segment.t1 = end_time;
    segment.p0 = current_position;
    segment.p1 = current_position;
    segment.v0 = Eigen::Vector2d::Zero();
    segment.v1 = Eigen::Vector2d::Zero();
    segment.yaw0 = current_yaw;
    segment.yaw1 = current_yaw;
    segment.yaw_rate0 = 0.0;
    segment.yaw_rate1 = 0.0;
    position_history_.push_back(current_position);
    yaw_history_.push_back(current_yaw);
    while (position_history_.size() > 4)
      position_history_.pop_front();
    while (yaw_history_.size() > 4)
      yaw_history_.pop_front();
    return segment;
  }

  void onWaypointTimer() {
    segment_start_time_ = segment_end_time_;
    segment_end_time_ = segment_start_time_ + timer_period_;
    current_segment_ = makeSegment(segment_start_time_, segment_end_time_);
  }

  void onScanTimer() {
    const rclcpp::Time stamp = now();
    const Motion motion = evaluateSegment(current_segment_, stamp.seconds());
    const auto scan = simulateScan(motion.pose, lidar_points_);

    const Eigen::Matrix3d rotation =
        Eigen::AngleAxisd(motion.pose.yaw, Eigen::Vector3d::UnitZ())
            .toRotationMatrix();
    const Eigen::Vector3d sensor_position(motion.pose.x, motion.pose.y,
                                          sensor_height_);
    for (const auto &point : scan->points) {
      const Eigen::Vector3d base_point(point.x, point.y, point.z);
      accumulated_world_points_.push_back(sensor_position +
                                          rotation * base_point);
    }

    ++scans_since_accumulated_;
    if (scans_since_accumulated_ >= accumulation_scans_) {
      onOdometryTimer();
      publishAccumulatedScan(stamp, motion.pose);
      accumulated_world_points_.clear();
      scans_since_accumulated_ = 0;
    }
    publishTruePose(stamp, motion.pose);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
                         "True pose: x=%.3f m, y=%.3f m, yaw=%.3f rad",
                         motion.pose.x, motion.pose.y,
                         normalizeAngle(motion.pose.yaw));
  }

  void onOdometryTimer() {
    const rclcpp::Time stamp = now();
    const double time = stamp.seconds();
    const double dt = time - last_odometry_time_;
    last_odometry_time_ = time;
    if (dt <= 0.0 || dt > 0.5)
      return;

    const Motion motion = evaluateSegment(current_segment_, time);
    const double cos_true_yaw = std::cos(motion.pose.yaw);
    const double sin_true_yaw = std::sin(motion.pose.yaw);
    const Eigen::Vector2d true_body_velocity(
        cos_true_yaw * motion.velocity_world.x() +
            sin_true_yaw * motion.velocity_world.y(),
        -sin_true_yaw * motion.velocity_world.x() +
            cos_true_yaw * motion.velocity_world.y());

    std::normal_distribution<double> normal(0.0, 1.0);
    const double linear_noise_std = std::sqrt(odom_linear_noise_cov_);
    const double angular_noise_std = std::sqrt(odom_angular_noise_cov_);
    Eigen::Vector2d measured_body_velocity = true_body_velocity;
    measured_body_velocity.x() += normal(rng_) * linear_noise_std;
    measured_body_velocity.y() += normal(rng_) * linear_noise_std;
    const double measured_yaw_rate =
        motion.yaw_rate + normal(rng_) * angular_noise_std;

    const double cos_odom_yaw = std::cos(odometry_pose_.yaw);
    const double sin_odom_yaw = std::sin(odometry_pose_.yaw);
    odometry_pose_.x += (cos_odom_yaw * measured_body_velocity.x() -
                         sin_odom_yaw * measured_body_velocity.y()) *
                        dt;
    odometry_pose_.y += (sin_odom_yaw * measured_body_velocity.x() +
                         cos_odom_yaw * measured_body_velocity.y()) *
                        dt;
    odometry_pose_.yaw =
        normalizeAngle(odometry_pose_.yaw + measured_yaw_rate * dt);

    publishOdometry(stamp, measured_body_velocity, measured_yaw_rate);
  }

  void publishOdometry(const rclcpp::Time &stamp,
                       const Eigen::Vector2d &body_velocity, double yaw_rate) {
    nav_msgs::msg::Odometry odometry;
    odometry.header.stamp = stamp;
    odometry.header.frame_id = odom_frame_;
    odometry.child_frame_id = base_frame_;
    odometry.pose.pose.position.x = odometry_pose_.x;
    odometry.pose.pose.position.y = odometry_pose_.y;
    odometry.pose.pose.position.z = sensor_height_;
    const Eigen::Quaterniond orientation(
        Eigen::AngleAxisd(odometry_pose_.yaw, Eigen::Vector3d::UnitZ()));
    odometry.pose.pose.orientation.x = orientation.x();
    odometry.pose.pose.orientation.y = orientation.y();
    odometry.pose.pose.orientation.z = orientation.z();
    odometry.pose.pose.orientation.w = orientation.w();
    odometry.twist.twist.linear.x = body_velocity.x();
    odometry.twist.twist.linear.y = body_velocity.y();
    odometry.twist.twist.angular.z = yaw_rate;
    odometry.twist.covariance[0] = odom_linear_noise_cov_;
    odometry.twist.covariance[7] = odom_linear_noise_cov_;
    odometry.twist.covariance[35] = odom_angular_noise_cov_;
    odometry_pub_->publish(odometry);

    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = stamp;
    transform.header.frame_id = odom_frame_;
    transform.child_frame_id = base_frame_;
    transform.transform.translation.x = odometry_pose_.x;
    transform.transform.translation.y = odometry_pose_.y;
    transform.transform.translation.z = sensor_height_;
    transform.transform.rotation.x = orientation.x();
    transform.transform.rotation.y = orientation.y();
    transform.transform.rotation.z = orientation.z();
    transform.transform.rotation.w = orientation.w();
    tf_broadcaster_->sendTransform(transform);
  }

  void publishAccumulatedScan(const rclcpp::Time &stamp, const Pose2D &pose) {
    const Eigen::Matrix3d rotation =
        Eigen::AngleAxisd(pose.yaw, Eigen::Vector3d::UnitZ())
            .toRotationMatrix();
    const Eigen::Vector3d sensor_position(pose.x, pose.y, sensor_height_);
    pcl::PointCloud<pcl::PointXYZ> cloud;
    cloud.points.reserve(accumulated_world_points_.size());
    for (const auto &world_point : accumulated_world_points_) {
      const Eigen::Vector3d base_point =
          rotation.transpose() * (world_point - sensor_position);
      cloud.points.emplace_back(static_cast<float>(base_point.x()),
                                static_cast<float>(base_point.y()),
                                static_cast<float>(base_point.z()));
    }
    cloud.width = static_cast<uint32_t>(cloud.size());
    cloud.height = 1;
    cloud.is_dense = true;

    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(cloud, msg);
    msg.header.stamp = stamp;
    msg.header.frame_id = base_frame_;
    accumulated_scan_pub_->publish(msg);
  }

  pcl::PointCloud<pcl::PointXYZ>::Ptr simulateScan(const Pose2D &pose,
                                                   int num_points) {
    auto scan = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    scan->points.reserve(static_cast<size_t>(num_points));

    const double half_angle = vertical_half_angle_deg_ * kPi / 180.0;
    std::uniform_real_distribution<double> azimuth_distribution(0.0, 2.0 * kPi);
    std::uniform_real_distribution<double> elevation_distribution(-half_angle,
                                                                  half_angle);
    const Eigen::Vector3d sensor_position(pose.x, pose.y, sensor_height_);
    const double cos_yaw = std::cos(pose.yaw);
    const double sin_yaw = std::sin(pose.yaw);

    for (int beam = 0; beam < num_points; ++beam) {
      const Eigen::Vector2d fixed_direction =
          beam < static_cast<int>(beam_directions_.size())
              ? beam_directions_[static_cast<size_t>(beam)]
              : Eigen::Vector2d(azimuth_distribution(rng_),
                                elevation_distribution(rng_));
      double azimuth = fixed_direction.x();
      double elevation = fixed_direction.y();
      Eigen::Vector3d world_hit;
      int attempts = 0;
      while (!raycast(pose, azimuth, elevation, world_hit) && attempts < 100) {
        azimuth = azimuth_distribution(rng_);
        elevation = elevation_distribution(rng_);
        ++attempts;
      }
      if (attempts >= 100)
        continue;

      const Eigen::Vector3d relative = world_hit - sensor_position;
      const Eigen::Vector3d base_point(
          cos_yaw * relative.x() + sin_yaw * relative.y(),
          -sin_yaw * relative.x() + cos_yaw * relative.y(), relative.z());
      scan->points.emplace_back(static_cast<float>(base_point.x()),
                                static_cast<float>(base_point.y()),
                                static_cast<float>(base_point.z()));
    }
    if (static_cast<int>(scan->points.size()) < num_points) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                           "Only generated %zu of %d scan points",
                           scan->points.size(), num_points);
    }
    scan->width = static_cast<uint32_t>(scan->points.size());
    scan->height = 1;
    scan->is_dense = true;
    return scan;
  }

  bool raycast(const Pose2D &pose, double azimuth, double elevation,
               Eigen::Vector3d &hit) const {
    const double cos_elevation = std::cos(elevation);
    const double sin_elevation = std::sin(elevation);
    if (cos_elevation < 1e-9)
      return false;

    const double world_azimuth = pose.yaw + azimuth;
    const double hx = std::cos(world_azimuth);
    const double hy = std::sin(world_azimuth);

    int col = 0, row = 0;
    if (!map_.worldToCell(pose.x, pose.y, col, row) ||
        !map_.isFreeCell(col, row))
      return false;

    double floor_horizontal_distance = std::numeric_limits<double>::infinity();
    if (sin_elevation < -1e-9) {
      const double floor_distance_3d = -sensor_height_ / sin_elevation;
      floor_horizontal_distance = floor_distance_3d * cos_elevation;
    }

    int step_x = 0;
    double max_x = std::numeric_limits<double>::infinity();
    double delta_x = std::numeric_limits<double>::infinity();
    if (hx > 1e-12) {
      step_x = 1;
      max_x = (map_.origin_x + static_cast<double>(col + 1) * map_.resolution -
               pose.x) /
              hx;
      delta_x = map_.resolution / hx;
    } else if (hx < -1e-12) {
      step_x = -1;
      max_x = (map_.origin_x + static_cast<double>(col) * map_.resolution -
               pose.x) /
              hx;
      delta_x = map_.resolution / (-hx);
    }

    int step_y = 0;
    double max_y = std::numeric_limits<double>::infinity();
    double delta_y = std::numeric_limits<double>::infinity();
    if (hy > 1e-12) {
      step_y = 1;
      max_y = (map_.origin_y + static_cast<double>(row + 1) * map_.resolution -
               pose.y) /
              hy;
      delta_y = map_.resolution / hy;
    } else if (hy < -1e-12) {
      step_y = -1;
      max_y = (map_.origin_y + static_cast<double>(row) * map_.resolution -
               pose.y) /
              hy;
      delta_y = map_.resolution / (-hy);
    }

    while (true) {
      const double next_cell_distance = std::min(max_x, max_y);
      if (floor_horizontal_distance < next_cell_distance) {
        const double distance = floor_horizontal_distance / cos_elevation;
        if (distance > max_range_)
          return false;
        hit = {pose.x + hx * floor_horizontal_distance,
               pose.y + hy * floor_horizontal_distance, 0.0};
        return true;
      }

      double horizontal_distance = 0.0;
      if (max_x < max_y) {
        col += step_x;
        horizontal_distance = max_x;
        max_x += delta_x;
      } else {
        row += step_y;
        horizontal_distance = max_y;
        max_y += delta_y;
      }
      if (!map_.inBounds(col, row))
        return false;
      const double distance = horizontal_distance / cos_elevation;
      if (distance > max_range_)
        return false;

      if (map_.isOccupied(col, row)) {
        const double z = sensor_height_ + distance * sin_elevation;
        if (z >= 0.0 && z <= wall_height_) {
          hit = {pose.x + hx * horizontal_distance,
                 pose.y + hy * horizontal_distance, z};
          return true;
        }
      }
    }
  }

  void publishTruePose(const rclcpp::Time &stamp, const Pose2D &pose) {
    visualization_msgs::msg::Marker marker;
    marker.header.stamp = stamp;
    marker.header.frame_id = map_frame_;
    marker.ns = "simulation";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::ARROW;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = pose.x;
    marker.pose.position.y = pose.y;
    marker.pose.position.z = sensor_height_;
    const Eigen::Quaterniond orientation(
        Eigen::AngleAxisd(pose.yaw, Eigen::Vector3d::UnitZ()));
    marker.pose.orientation.x = orientation.x();
    marker.pose.orientation.y = orientation.y();
    marker.pose.orientation.z = orientation.z();
    marker.pose.orientation.w = orientation.w();
    marker.scale.x = 1.0;
    marker.scale.y = 0.05;
    marker.scale.z = 0.05;
    marker.color.r = 0.1F;
    marker.color.g = 0.9F;
    marker.color.b = 0.2F;
    marker.color.a = 1.0F;
    marker_pub_->publish(marker);
    appendAndPublishPath(gt_path_, gt_path_pub_, stamp, pose);
    appendAndPublishPath(odom_path_, odom_path_pub_, stamp, odometry_pose_);
  }

  void appendAndPublishPath(
      nav_msgs::msg::Path &path,
      const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr &pub,
      const rclcpp::Time &stamp, const Pose2D &p) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header.stamp = stamp;
    ps.header.frame_id = map_frame_;
    ps.pose.position.x = p.x;
    ps.pose.position.y = p.y;
    ps.pose.position.z = sensor_height_;
    const Eigen::Quaterniond q(
        Eigen::AngleAxisd(p.yaw, Eigen::Vector3d::UnitZ()));
    ps.pose.orientation.x = q.x();
    ps.pose.orientation.y = q.y();
    ps.pose.orientation.z = q.z();
    ps.pose.orientation.w = q.w();
    path.header.stamp = stamp;
    path.poses.push_back(ps);
    if (path.poses.size() > 600)
      path.poses.erase(path.poses.begin());
    pub->publish(path);
  }

  void updateCurrentPoseForMarker() {
    const Motion motion = currentMotion();
    publishTruePose(now(), motion.pose);
  }

  void publishMap() {
    const rclcpp::Time stamp = now();
    nav_msgs::msg::OccupancyGrid grid;
    grid.header.stamp = stamp;
    grid.header.frame_id = map_frame_;
    grid.info.map_load_time = stamp;
    grid.info.resolution = static_cast<float>(map_.resolution);
    grid.info.width = static_cast<uint32_t>(map_.width);
    grid.info.height = static_cast<uint32_t>(map_.height);
    grid.info.origin.position.x = map_.origin_x;
    grid.info.origin.position.y = map_.origin_y;
    grid.info.origin.position.z = 0.0;
    grid.info.origin.orientation.w = 1.0;
    // 2D 占据地图保持完整：表面采样只影响 3D 点云，不会挖空栅格。
    grid.data = map_.occupancy;
    map_pub_->publish(grid);

    sensor_msgs::msg::PointCloud2 cloud_msg;
    pcl::toROSMsg(*map_cloud_, cloud_msg);
    cloud_msg.header.stamp = stamp;
    cloud_msg.header.frame_id = map_frame_;
    map_cloud_pub_->publish(cloud_msg);
  }

  std::string map_file_;
  double resolution_ = 0.05;
  double origin_x_ = -7.5;
  double origin_y_ = -0.5;
  double wall_height_ = 5.0;
  double wall_sample_step_ = 0.2;
  double sensor_height_ = 0.3;
  double timer_period_ = 1.0;
  double warmup_period_ = 1.0;
  double scan_period_ = 0.2;
  double odom_period_ = 0.01;
  int lidar_points_ = 400;
  double pose_std_xy_ = 0.25;
  double pose_std_yaw_ = 0.15;
  double vertical_half_angle_deg_ = 30.0;
  double max_range_ = 30.0;
  double odom_linear_noise_cov_ = 0.01;
  double odom_angular_noise_cov_ = 0.0003;
  std::string map_frame_ = "map";
  std::string odom_frame_ = "odom";
  std::string base_frame_ = "base_link";
  std::vector<double> initial_pose_{0.0, 0.0, 0.0};
  int accumulation_scans_ = 10;

  hw6::MapData map_;
  pcl::PointCloud<pcl::PointXYZ>::Ptr map_cloud_;
  Pose2D pose_;
  Pose2D odometry_pose_;
  double last_odometry_time_ = 0.0;
  std::mt19937 rng_;

  std::deque<Eigen::Vector2d> position_history_;
  std::deque<double> yaw_history_;
  Segment current_segment_;
  double segment_start_time_ = 0.0;
  double segment_end_time_ = 0.0;
  std::vector<Eigen::Vector3d> accumulated_world_points_;
  std::vector<Eigen::Vector2d> beam_directions_;
  int scans_since_accumulated_ = 0;

  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_cloud_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
      accumulated_scan_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr gt_path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr odom_path_pub_;
  nav_msgs::msg::Path gt_path_;
  nav_msgs::msg::Path odom_path_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr warmup_timer_;
  rclcpp::TimerBase::SharedPtr waypoint_timer_;
  rclcpp::TimerBase::SharedPtr scan_timer_;
  rclcpp::TimerBase::SharedPtr odometry_timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimulationNode>());
  rclcpp::shutdown();
  return 0;
}
