#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cctype>
#include <fstream>
#include <limits>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker_array.hpp>

namespace {

constexpr double kPi = 3.14159265358979323846;

double normalizeAngle(double angle) {
  while (angle > kPi) angle -= 2.0 * kPi;
  while (angle < -kPi) angle += 2.0 * kPi;
  return angle;
}

geometry_msgs::msg::Quaternion yawToQuaternion(double yaw) {
  geometry_msgs::msg::Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(0.5 * yaw);
  q.w = std::cos(0.5 * yaw);
  return q;
}

double yawFromQuaternion(const geometry_msgs::msg::Quaternion& q) {
  const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  if (norm < 1e-9) {
    return 0.0;
  }
  const double x = q.x / norm;
  const double y = q.y / norm;
  const double z = q.z / norm;
  const double w = q.w / norm;
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

std::string nextToken(std::istream& input) {
  char c = 0;
  while (input.get(c)) {
    if (c == '#') {
      std::string ignored;
      std::getline(input, ignored);
      continue;
    }
    if (std::isspace(static_cast<unsigned char>(c))) {
      continue;
    }

    std::string token(1, c);
    while (input.get(c) && !std::isspace(static_cast<unsigned char>(c))) {
      if (c == '#') {
        std::string ignored;
        std::getline(input, ignored);
        break;
      }
      token.push_back(c);
    }
    return token;
  }
  return {};
}

struct MapData {
  int width = 0;
  int height = 0;
  double resolution = 0.05;
  double origin_x = 0.0;
  double origin_y = 0.0;
  std::vector<int8_t> occupancy;

  bool inBounds(int col, int row) const {
    return col >= 0 && row >= 0 && col < width && row < height;
  }

  bool isOccupied(int col, int row) const {
    return !inBounds(col, row) || occupancy[static_cast<size_t>(row) * width + col] >= 50;
  }

  bool isFreeCell(int col, int row) const { return inBounds(col, row) && !isOccupied(col, row); }

  bool worldToCell(double x, double y, int& col, int& row) const {
    col = static_cast<int>(std::floor((x - origin_x) / resolution));
    row = static_cast<int>(std::floor((y - origin_y) / resolution));
    return inBounds(col, row);
  }

  double cellCenterX(int col) const {
    return origin_x + (static_cast<double>(col) + 0.5) * resolution;
  }

  double cellCenterY(int row) const {
    return origin_y + (static_cast<double>(row) + 0.5) * resolution;
  }
};

MapData loadMapPGM(const std::string& path, double resolution, double origin_x, double origin_y) {
  std::ifstream input(path, std::ios::binary);
  if (!input) {
    throw std::runtime_error("Failed to open map file: " + path);
  }

  const std::string magic = nextToken(input);
  if (magic != "P5") {
    throw std::runtime_error("Only binary PGM (P5) maps are supported: " + path);
  }

  const int width = std::stoi(nextToken(input));
  const int height = std::stoi(nextToken(input));
  const int max_value = std::stoi(nextToken(input));
  if (width <= 0 || height <= 0 || max_value <= 0 || max_value > 255) {
    throw std::runtime_error("Invalid PGM header in " + path);
  }

  std::vector<unsigned char> raw(static_cast<size_t>(width) * height);
  input.read(reinterpret_cast<char*>(raw.data()), static_cast<std::streamsize>(raw.size()));
  if (!input) {
    throw std::runtime_error("PGM file is truncated: " + path);
  }

  MapData map;
  map.width = width;
  map.height = height;
  map.resolution = resolution;
  map.origin_x = origin_x;
  map.origin_y = origin_y;
  map.occupancy.resize(raw.size());

  // PGM rows run from top to bottom; OccupancyGrid rows start at the bottom left.
  for (int top_row = 0; top_row < height; ++top_row) {
    const int bottom_row = height - 1 - top_row;
    for (int col = 0; col < width; ++col) {
      const unsigned char pixel = raw[static_cast<size_t>(top_row) * width + col];
      map.occupancy[static_cast<size_t>(bottom_row) * width + col] =
          (pixel < max_value / 2) ? static_cast<int8_t>(100) : static_cast<int8_t>(0);
    }
  }

  return map;
}

}  // namespace

class SimulationNode : public rclcpp::Node {
public:
  SimulationNode() : Node("simulation_node") {
    const std::string default_map_file =
        ament_index_cpp::get_package_share_directory("hw7_navigation") + "/map/map.pgm";

    map_file_ = declare_parameter<std::string>("map_file", default_map_file);
    resolution_ = declare_parameter<double>("resolution", 0.05);
    origin_x_ = declare_parameter<double>("origin_x", -15.0);
    origin_y_ = declare_parameter<double>("origin_y", -1.0);

    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");

    update_rate_ = declare_parameter<double>("update_rate", 50.0);
    scan_rate_ = declare_parameter<double>("scan_rate", 10.0);
    scan_rays_ = declare_parameter<int>("scan_rays", 360);
    scan_range_min_ = declare_parameter<double>("scan_range_min", 0.05);
    scan_range_max_ = declare_parameter<double>("scan_range_max", 10.0);
    scan_noise_stddev_ = declare_parameter<double>("scan_noise_stddev", 0.0);

    robot_radius_ = declare_parameter<double>("robot_radius", 0.20);
    max_linear_speed_ = declare_parameter<double>("max_linear_speed", 2.0);
    max_angular_speed_ = declare_parameter<double>("max_angular_speed", 2.0);
    cmd_vel_timeout_ = declare_parameter<double>("cmd_vel_timeout", 0.5);
    initial_pose_ = declare_parameter<std::vector<double>>("initial_pose", {0.0, 0.0, 0.0});

    global_costmap_topic_ =
        declare_parameter<std::string>("global_costmap_topic", "simulation/global_costmap");
    ground_truth_topic_ =
        declare_parameter<std::string>("ground_truth_topic", "ground_truth/pose");
    robot_marker_topic_ =
        declare_parameter<std::string>("robot_marker_topic", "simulation/robot");

    const int seed = declare_parameter<int>("seed", 42);

    if (initial_pose_.size() < 3) {
      throw std::runtime_error("initial_pose must be [x, y, yaw]");
    }
    if (update_rate_ <= 0.0 || scan_rate_ <= 0.0) {
      throw std::runtime_error("update_rate and scan_rate must be positive");
    }
    if (scan_rays_ < 2) {
      throw std::runtime_error("scan_rays must be at least 2");
    }
    if (scan_range_min_ < 0.0 || scan_range_max_ <= scan_range_min_) {
      throw std::runtime_error("scan ranges must satisfy 0 <= range_min < range_max");
    }
    if (robot_radius_ <= 0.0) {
      throw std::runtime_error("robot_radius must be positive");
    }
    if (cmd_vel_timeout_ <= 0.0) {
      throw std::runtime_error("cmd_vel_timeout must be positive");
    }
    rng_.seed(static_cast<std::mt19937::result_type>(seed));

    map_ = loadMapPGM(map_file_, resolution_, origin_x_, origin_y_);

    pose_.x = initial_pose_[0];
    pose_.y = initial_pose_[1];
    pose_.yaw = normalizeAngle(initial_pose_[2]);
    if (!isCollisionFree(pose_.x, pose_.y)) {
      const auto snapped = nearestCollisionFreePose(pose_.x, pose_.y);
      if (!snapped.first) {
        throw std::runtime_error("No collision-free cell found for the initial pose");
      }
      RCLCPP_WARN(get_logger(),
                  "Initial pose is in collision; moving it to the closest collision-free cell "
                  "(%.3f, %.3f)",
                  snapped.second.x, snapped.second.y);
      pose_.x = snapped.second.x;
      pose_.y = snapped.second.y;
    }

    auto static_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("map", static_qos);
    global_costmap_pub_ =
        create_publisher<nav_msgs::msg::OccupancyGrid>(global_costmap_topic_, static_qos);
    scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("scan", 10);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 20);
    ground_truth_pub_ =
        create_publisher<geometry_msgs::msg::PoseStamped>(ground_truth_topic_, 20);
    robot_marker_pub_ =
        create_publisher<visualization_msgs::msg::MarkerArray>(robot_marker_topic_, 20);

    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", 10, std::bind(&SimulationNode::onCmdVel, this, std::placeholders::_1));
    initial_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "initialpose", 10,
        std::bind(&SimulationNode::onInitialPose, this, std::placeholders::_1));
    (void)cmd_vel_sub_;
    (void)initial_pose_sub_;

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    static_tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);

    publishStaticTransform();
    publishMap();
    publishGlobalCostmap();

    last_update_time_ = now();
    publishState(last_update_time_, 0.0, 0.0, 0.0);

    update_timer_ = create_wall_timer(
        std::chrono::duration<double>(1.0 / update_rate_),
        std::bind(&SimulationNode::onUpdate, this));
    scan_timer_ = create_wall_timer(
        std::chrono::duration<double>(1.0 / scan_rate_),
        std::bind(&SimulationNode::onScan, this));

    RCLCPP_INFO(get_logger(), "Loaded map %s: %dx%d cells, %.3f m/cell, origin=(%.2f, %.2f)",
                map_file_.c_str(), map_.width, map_.height, map_.resolution, map_.origin_x,
                map_.origin_y);
    RCLCPP_INFO(get_logger(),
                "Simulation rates: state %.1f Hz, scan %.1f Hz (%d rays), robot radius %.2f m, "
                "scan range [%.2f, %.2f] m",
                update_rate_, scan_rate_, scan_rays_, robot_radius_, scan_range_min_,
                scan_range_max_);
    RCLCPP_INFO(get_logger(),
                "Publishing the raw map as the global costmap on %s for the planner StaticLayer",
                global_costmap_topic_.c_str());
  }

private:
  struct Pose2D {
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
  };

  bool isCollisionFree(double x, double y) const {
    int col = 0;
    int row = 0;
    if (!map_.worldToCell(x, y, col, row) || map_.isOccupied(col, row)) {
      return false;
    }

    const int radius_cells = static_cast<int>(std::ceil(robot_radius_ / map_.resolution));
    const double radius_sq = robot_radius_ * robot_radius_;

    for (int r = row - radius_cells; r <= row + radius_cells; ++r) {
      for (int c = col - radius_cells; c <= col + radius_cells; ++c) {
        if (!map_.isOccupied(c, r)) {
          continue;
        }
        // Use occupied cell centers, matching the convention of Nav2's costmap
        // (robot radius is compared with distance to the obstacle cell center).
        const double dx = x - map_.cellCenterX(c);
        const double dy = y - map_.cellCenterY(r);
        if (dx * dx + dy * dy < radius_sq - 1e-12) {
          return false;
        }
      }
    }
    return true;
  }

  // Returns {found, pose}. The yaw of the found pose is zero.
  std::pair<bool, Pose2D> nearestCollisionFreePose(double x, double y) const {
    double best_distance = std::numeric_limits<double>::infinity();
    Pose2D best_pose;
    for (int row = 0; row < map_.height; ++row) {
      for (int col = 0; col < map_.width; ++col) {
        if (!map_.isFreeCell(col, row)) {
          continue;
        }
        const double cx = map_.cellCenterX(col);
        const double cy = map_.cellCenterY(row);
        const double distance = (cx - x) * (cx - x) + (cy - y) * (cy - y);
        if (distance >= best_distance) {
          continue;
        }
        if (!isCollisionFree(cx, cy)) {
          continue;
        }
        best_distance = distance;
        best_pose.x = cx;
        best_pose.y = cy;
      }
    }
    return {std::isfinite(best_distance), best_pose};
  }

  void onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg) {
    if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->linear.y) ||
        !std::isfinite(msg->angular.z)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "Ignoring non-finite velocity command");
      return;
    }
    cmd_vx_ = std::clamp(msg->linear.x, -max_linear_speed_, max_linear_speed_);
    cmd_vy_ = std::clamp(msg->linear.y, -max_linear_speed_, max_linear_speed_);
    cmd_wz_ = std::clamp(msg->angular.z, -max_angular_speed_, max_angular_speed_);
    cmd_stamp_ = now();
    cmd_received_ = true;
  }

  void onInitialPose(
      const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
    if (!msg->header.frame_id.empty() && msg->header.frame_id != map_frame_) {
      RCLCPP_WARN(get_logger(),
                  "Pose estimate is in frame '%s', but the simulator sets the pose in '%s'; "
                  "interpreting it in '%s'",
                  msg->header.frame_id.c_str(), map_frame_.c_str(), map_frame_.c_str());
    }

    const auto& pose = msg->pose.pose;
    double x = pose.position.x;
    double y = pose.position.y;
    double yaw = normalizeAngle(yawFromQuaternion(pose.orientation));
    if (!std::isfinite(x) || !std::isfinite(y)) {
      RCLCPP_WARN(get_logger(), "Ignoring pose estimate with non-finite position");
      return;
    }

    if (!isCollisionFree(x, y)) {
      const auto snapped = nearestCollisionFreePose(x, y);
      if (!snapped.first) {
        RCLCPP_WARN(get_logger(), "Ignoring pose estimate: no collision-free cell found");
        return;
      }
      RCLCPP_WARN(get_logger(),
                  "Pose estimate is in collision; moving it to the closest collision-free cell "
                  "(%.3f, %.3f)",
                  snapped.second.x, snapped.second.y);
      x = snapped.second.x;
      y = snapped.second.y;
    }

    pose_.x = x;
    pose_.y = y;
    pose_.yaw = yaw;
    cmd_received_ = false;
    cmd_vx_ = 0.0;
    cmd_vy_ = 0.0;
    cmd_wz_ = 0.0;
    last_update_time_ = now();
    publishState(last_update_time_, 0.0, 0.0, 0.0);

    RCLCPP_INFO(get_logger(), "Pose estimate applied: x=%.3f m, y=%.3f m, yaw=%.3f rad", x, y,
                yaw);
  }

  void onUpdate() {
    const rclcpp::Time stamp = now();
    double dt = (stamp - last_update_time_).seconds();
    last_update_time_ = stamp;
    if (dt <= 0.0) {
      return;
    }
    dt = std::min(dt, 0.2);

    const bool command_is_fresh =
        cmd_received_ && (stamp - cmd_stamp_).seconds() <= cmd_vel_timeout_;
    const double vx = command_is_fresh ? cmd_vx_ : 0.0;
    const double vy = command_is_fresh ? cmd_vy_ : 0.0;
    const double wz = command_is_fresh ? cmd_wz_ : 0.0;

    const double old_x = pose_.x;
    const double old_y = pose_.y;
    const double old_yaw = pose_.yaw;

    const double new_yaw = normalizeAngle(old_yaw + wz * dt);
    const double mid_yaw = old_yaw + 0.5 * wz * dt;
    const double dx = (vx * std::cos(mid_yaw) - vy * std::sin(mid_yaw)) * dt;
    const double dy = (vx * std::sin(mid_yaw) + vy * std::cos(mid_yaw)) * dt;

    bool moved = false;
    if (isCollisionFree(pose_.x + dx, pose_.y + dy)) {
      pose_.x += dx;
      pose_.y += dy;
      moved = true;
    } else {
      // Try to slide along whichever axis is still free.
      if (isCollisionFree(pose_.x + dx, pose_.y)) {
        pose_.x += dx;
        moved = moved || std::abs(dx) > 1e-9;
      }
      if (isCollisionFree(pose_.x, pose_.y + dy)) {
        pose_.y += dy;
        moved = moved || std::abs(dy) > 1e-9;
      }
      if (!moved && (std::abs(dx) + std::abs(dy) > 1e-9)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "Collision: translational velocity blocked by an obstacle");
      }
    }
    pose_.yaw = new_yaw;

    const double actual_dx = pose_.x - old_x;
    const double actual_dy = pose_.y - old_y;
    const double actual_vx =
        (actual_dx * std::cos(mid_yaw) + actual_dy * std::sin(mid_yaw)) / dt;
    const double actual_vy =
        (-actual_dx * std::sin(mid_yaw) + actual_dy * std::cos(mid_yaw)) / dt;
    const double actual_wz = normalizeAngle(pose_.yaw - old_yaw) / dt;

    publishState(stamp, actual_vx, actual_vy, actual_wz);
  }

  void onScan() {
    const rclcpp::Time stamp = now();
    sensor_msgs::msg::LaserScan scan;
    scan.header.stamp = stamp;
    scan.header.frame_id = base_frame_;
    scan.angle_min = static_cast<float>(-kPi);
    scan.angle_increment = static_cast<float>(2.0 * kPi / scan_rays_);
    scan.angle_max = static_cast<float>(
        scan.angle_min + scan.angle_increment * static_cast<double>(scan_rays_ - 1));
    scan.time_increment = 0.0F;
    scan.scan_time = static_cast<float>(1.0 / scan_rate_);
    scan.range_min = static_cast<float>(scan_range_min_);
    scan.range_max = static_cast<float>(scan_range_max_);
    scan.ranges.assign(static_cast<size_t>(scan_rays_),
                       std::numeric_limits<float>::infinity());

    std::normal_distribution<double> range_noise(0.0, scan_noise_stddev_);
    for (int i = 0; i < scan_rays_; ++i) {
      const double angle =
          scan.angle_min + static_cast<double>(i) * scan.angle_increment;
      double range = 0.0;
      if (!raycast2D(pose_.x, pose_.y, pose_.yaw + angle, range)) {
        continue;
      }
      if (scan_noise_stddev_ > 0.0) {
        range += range_noise(rng_);
      }
      if (range < scan_range_min_) {
        range = scan_range_min_;
      }
      if (range > scan_range_max_) {
        continue;
      }
      scan.ranges[static_cast<size_t>(i)] = static_cast<float>(range);
    }

    scan_pub_->publish(scan);
  }

  bool raycast2D(double x, double y, double angle, double& range) const {
    int col = 0;
    int row = 0;
    if (!map_.worldToCell(x, y, col, row) || map_.isOccupied(col, row)) {
      return false;
    }

    const double hx = std::cos(angle);
    const double hy = std::sin(angle);
    const double inf = std::numeric_limits<double>::infinity();

    int step_x = 0;
    double max_x = inf;
    double delta_x = inf;
    if (hx > 1e-12) {
      step_x = 1;
      max_x = (map_.origin_x + static_cast<double>(col + 1) * map_.resolution - x) / hx;
      delta_x = map_.resolution / hx;
    } else if (hx < -1e-12) {
      step_x = -1;
      max_x = (map_.origin_x + static_cast<double>(col) * map_.resolution - x) / hx;
      delta_x = map_.resolution / (-hx);
    }

    int step_y = 0;
    double max_y = inf;
    double delta_y = inf;
    if (hy > 1e-12) {
      step_y = 1;
      max_y = (map_.origin_y + static_cast<double>(row + 1) * map_.resolution - y) / hy;
      delta_y = map_.resolution / hy;
    } else if (hy < -1e-12) {
      step_y = -1;
      max_y = (map_.origin_y + static_cast<double>(row) * map_.resolution - y) / hy;
      delta_y = map_.resolution / (-hy);
    }

    while (true) {
      double distance = 0.0;
      if (max_x < max_y) {
        distance = max_x;
        col += step_x;
        max_x += delta_x;
      } else {
        distance = max_y;
        row += step_y;
        max_y += delta_y;
      }
      if (distance > scan_range_max_) {
        return false;
      }
      if (!map_.inBounds(col, row)) {
        return false;
      }
      if (map_.isOccupied(col, row)) {
        range = distance;
        return true;
      }
    }
  }

  void publishStaticTransform() {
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

  void publishState(const rclcpp::Time& stamp, double vx, double vy, double wz) {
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

  void publishRobotMarker(const rclcpp::Time& stamp,
                          const geometry_msgs::msg::Quaternion& orientation) {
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
    grid.data = map_.occupancy;
    map_pub_->publish(grid);
  }

  void publishGlobalCostmap() {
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
    // The simulator's global costmap is intentionally just the raw occupancy
    // map. The student loads this topic as a StaticLayer in the planner's
    // global_costmap, and adds inflation there.
    grid.data = map_.occupancy;
    global_costmap_pub_->publish(grid);
  }

  std::string map_file_;
  double resolution_ = 0.05;
  double origin_x_ = -15.0;
  double origin_y_ = -1.0;
  std::string map_frame_ = "map";
  std::string odom_frame_ = "odom";
  std::string base_frame_ = "base_link";

  double update_rate_ = 50.0;
  double scan_rate_ = 10.0;
  int scan_rays_ = 360;
  double scan_range_min_ = 0.05;
  double scan_range_max_ = 10.0;
  double scan_noise_stddev_ = 0.0;

  double robot_radius_ = 0.20;
  double max_linear_speed_ = 2.0;
  double max_angular_speed_ = 2.0;
  double cmd_vel_timeout_ = 0.5;
  std::vector<double> initial_pose_;

  std::string global_costmap_topic_;
  std::string ground_truth_topic_;
  std::string robot_marker_topic_;

  MapData map_;
  Pose2D pose_;
  std::mt19937 rng_;

  double cmd_vx_ = 0.0;
  double cmd_vy_ = 0.0;
  double cmd_wz_ = 0.0;
  bool cmd_received_ = false;
  rclcpp::Time cmd_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_update_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr global_costmap_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr ground_truth_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr robot_marker_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      initial_pose_sub_;
  rclcpp::TimerBase::SharedPtr update_timer_;
  rclcpp::TimerBase::SharedPtr scan_timer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimulationNode>());
  rclcpp::shutdown();
  return 0;
}
