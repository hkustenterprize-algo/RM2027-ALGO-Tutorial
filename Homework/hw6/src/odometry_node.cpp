#include <algorithm>
#include <cmath>
#include <deque>
#include <iterator>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/callback_group.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/factors/gicp_factor.hpp>
#include <small_gicp/points/point_cloud.hpp>
#include <small_gicp/registration/reduction.hpp>
#include <small_gicp/registration/registration.hpp>
#include <small_gicp/util/downsampling.hpp>
#include <small_gicp/util/normal_estimation.hpp>

#include "hw6_localization/imu_preintegration.hpp"
#include "hw6_localization/odometry_model.hpp"

namespace {

Eigen::Matrix<double, 6, 6> makeCovariance(const std::vector<double>& values,
                                           const std::string& name) {
  if (values.size() == 6) {
    Eigen::Matrix<double, 6, 6> matrix = Eigen::Matrix<double, 6, 6>::Zero();
    for (int i = 0; i < 6; ++i) matrix(i, i) = values[i];
    return matrix;
  }
  if (values.size() == 36) {
    Eigen::Matrix<double, 6, 6> matrix;
    for (int row = 0; row < 6; ++row) {
      for (int col = 0; col < 6; ++col) {
        matrix(row, col) = values[static_cast<size_t>(row * 6 + col)];
      }
    }
    return matrix;
  }
  throw std::runtime_error(name + " must contain 6 diagonal values or 36 row-major values");
}

}  // namespace

class OdometryNode : public rclcpp::Node {
public:
  OdometryNode() : Node("odometry_node") {
    map_file_ = this->declare_parameter<std::string>(
        "map_file", ament_index_cpp::get_package_share_directory("hw6_localization") + "/map/map.pgm");
    resolution_ = this->declare_parameter<double>("resolution", 0.05);
    origin_x_ = this->declare_parameter<double>("origin_x", -7.5);
    origin_y_ = this->declare_parameter<double>("origin_y", -0.5);
    sensor_height_ = this->declare_parameter<double>("sensor_height", 0.3);
    scan_topic_ = this->declare_parameter<std::string>("scan_topic", "simulation/scan");
    imu_topic_ = this->declare_parameter<std::string>("imu_topic", "simulation/imu");
    map_frame_ = this->declare_parameter<std::string>("map_frame", "map");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_link");
    initial_pose_ = this->declare_parameter<std::vector<double>>("initial_pose", {0.0, 0.0, 0.0});
    lidar_voxel_size_ = this->declare_parameter<double>("lidar_voxel_size", 0.1);
    num_neighbors_ = this->declare_parameter<int>("num_neighbors", 20);
    local_map_frames_ = this->declare_parameter<int>("local_map_frames", 20);

    const auto q_values = this->declare_parameter<std::vector<double>>(
        "q", {0.01, 0.01, 0.01, 100.0, 100.0, 100.0});
    const auto r_lidar_values = this->declare_parameter<std::vector<double>>(
        "r_lidar", {0.01, 0.01, 0.01, 0.0001, 0.0001, 0.0001});
    const auto r_imu_values = this->declare_parameter<std::vector<double>>(
        "r_imu", {0.005 * 0.005, 0.005 * 0.005, 0.005 * 0.005, 0.05 * 0.05, 0.05 * 0.05,
                  0.05 * 0.05});

    if (initial_pose_.size() < 3) {
      throw std::runtime_error("initial_pose must be [x, y, yaw]");
    }

    Q_ = makeCovariance(q_values, "q");
    R_lidar_ = makeCovariance(r_lidar_values, "r_lidar");
    R_imu_ = makeCovariance(r_imu_values, "r_imu");

    // 初始状态：位置、初始朝向、零速度、零角速度、静止时的机体系比力 (0, 0, +g)。
    hw6_odom::State initial_state;
    initial_state.pos = Eigen::Vector3d(initial_pose_[0], initial_pose_[1], sensor_height_);
    initial_state.rot = hw6_odom::SO3(
        Eigen::AngleAxisd(initial_pose_[2], Eigen::Vector3d::UnitZ()).toRotationMatrix());
    initial_state.vel = Eigen::Vector3d::Zero();
    initial_state.omg = Eigen::Vector3d::Zero();
    initial_state.acc = Eigen::Vector3d(0.0, 0.0, hw6_odom::kGravity);

    hw6_odom::Covariance initial_covariance = hw6_odom::Covariance::Zero();
    initial_covariance.diagonal().segment<3>(0).setConstant(1e-4);
    initial_covariance.diagonal().segment<3>(3).setConstant(1e-4);
    initial_covariance.diagonal().segment<3>(6).setConstant(1e-2);
    initial_covariance.diagonal().segment<3>(9).setConstant(1e-2);
    initial_covariance.diagonal().segment<3>(12).setConstant(1e-2);

    filter_ = std::make_unique<hw6_odom::Filter>(initial_state, initial_covariance);
    double limits[hw6_odom::State::DOF];
    std::fill(std::begin(limits), std::end(limits), 1e-3);
    filter_->init_dyn_runtime_share(hw6_odom::processModel, hw6_odom::processJacobian,
                                    hw6_odom::processNoiseJacobian, 5, limits);

    last_lidar_pose_ = Eigen::Isometry3d::Identity();
    last_lidar_pose_.linear() = Eigen::Matrix3d(initial_state.rot);
    last_lidar_pose_.translation() = initial_state.pos;
    last_lidar_velocity_ = initial_state.vel;

    // ============================================================================
    // TODO(学生) 任务 1：创建订阅/发布逻辑和 TF。
    //
    // - 为 IMU 和点云各建一个互斥回调组，让多线程执行器能并行处理两类回调；
    // - 创建 IMU 和点云订阅；
    // - 创建 nav_msgs/msg/Odometry 发布器和 TF 广播器；
    // - TF 父帧使用 map_frame_，子帧使用 base_frame_。
    // 相关成员已声明；main() 中已经使用 MultiThreadedExecutor。
    // ============================================================================

    RCLCPP_WARN_ONCE(get_logger(),
                     "Odometry publish/subscribe logic is not implemented yet. "
                     "Follow the TODO comments in odometry_node.cpp.");
  }

private:
  void imuCallback(const sensor_msgs::msg::Imu::ConstSharedPtr msg) {
    // =========================================================================
    // TODO(学生) 任务 2：IMU 预积分和 IKFoM 更新。
    //
    // 先用消息时间戳计算 dt（第一条消息只记录时间），然后在 mutex 下：
    // 1. 把原始 IMU 积分到预积分 delta；
    // 2. 用 filter_->predict(dt, Q_, hw6_odom::Input{}) 做状态预测；
    // 3. 把 IMU 当作 [omega; a] 的输出观测更新滤波器：
    //      z_imu = [gyro; acc]
    //      h_imu(x) = [omega; a]
    //    H 在 omega、a 对应位置为单位阵，R = R_imu_。
    //    IKFoM 的迭代更新接口用法：
    //
    //      hw6_odom::Measurement6 z;
    //      z.segment<3>(0) = gyro;
    //      z.segment<3>(3) = acc;
    //      auto h_imu = [this](hw6_odom::State& state,
    //                          esekfom::dyn_runtime_share_datastruct<double>& data) {
    //        data.h_x = hw6_odom::imuMeasurementJacobian();
    //        data.h_v = Eigen::Matrix<double, 6, 6>::Identity();
    //        data.R = R_imu_;
    //        return hw6_odom::imuMeasurement(state);
    //      };
    //      filter_->update_iterated_dyn_runtime_share(z, h_imu);
    //
    // 所有对 filter_ 和预积分器的访问都在 mutex 下进行。
    // =========================================================================
    (void)msg;
  }

  void pointCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    // =========================================================================
    // TODO(学生) 任务 3：用滑动窗口局部地图做 GICP，并更新滤波器。
    //
    // 维护最近 local_map_frames_ 帧点云，每帧保存采集时的 ESKF 位姿。
    // 1. 当前扫描转为 small_gicp 格式，降采样并估计协方差
    //    （方法可以参考 localization_node.cpp）。
    // 2. 将 local_frames_ 中的历史扫描按各自 ESKF 位姿变换到 map 坐标系，
    //    组成滑动窗口局部地图，降采样、建 KdTree、估计协方差。
    // 3. 在 mutex 下取预积分 delta、上一帧位姿和速度，用预积分预测当前帧
    //    位姿作为 GICP 初始猜测：
    //
    //      hw6_odom::ImuPreintegrator local_integrator;
    //      local_integrator.setDelta(delta);
    //      guess = last_pose * local_integrator.predictRelativePose(
    //          last_pose.rotation(), last_velocity);
    //      auto result = registration_.align(
    //          *target_local_map, *current_cloud, *target_tree, guess);
    //
    // 4. 收敛且内点足够时，把 GICP 结果作为当前帧的全局位姿观测：
    //      z_lidar = [p_meas; 0]
    //      h_lidar(x) = [p_state; log(R_meas^T * R_state)]
    //    使用 poseMeasurementJacobian() / poseMeasurement()，
    //    R 使用 R_lidar_，IKFoM 更新方式与任务 2 相同。
    // 5. 更新滤波器后，从 filter_->get_x() 读取新的 ESKF 位姿和速度，更新
    //    last_lidar_pose_ 和 last_lidar_velocity_；这里的位姿是当前帧经过
    //    GICP 修正后的位姿，不是预测阶段用的初始猜测。然后把当前帧点云和
    //    这个更新后的 ESKF 位姿一起加入 local_frames_，超过 local_map_frames_
    //    时弹出最旧的一帧。清空预积分 delta，使下一帧雷达从当前时刻重新开始
    //    积分，避免同一段 IMU 数据被重复使用。如果本次 GICP 被拒绝，则跳过
    //    滤波器更新，但仍要用当前的 ESKF 预测位姿更新 last_lidar_pose_ /
    //    last_lidar_velocity_、清空预积分 delta，并把当前帧加入窗口。
    // 6. 发布 TF 和 nav_msgs/msg/Odometry。
    // =========================================================================
    (void)msg;
  }

  std::string map_file_;
  double resolution_ = 0.05;
  double origin_x_ = -7.5;
  double origin_y_ = -0.5;
  double sensor_height_ = 0.3;
  std::string scan_topic_;
  std::string imu_topic_;
  std::string map_frame_;
  std::string base_frame_;
  std::vector<double> initial_pose_;
  double lidar_voxel_size_ = 0.1;
  int num_neighbors_ = 20;
  int local_map_frames_ = 20;

  Eigen::Matrix<double, 6, 6> Q_;
  Eigen::Matrix<double, 6, 6> R_lidar_;
  Eigen::Matrix<double, 6, 6> R_imu_;

  std::unique_ptr<hw6_odom::Filter> filter_;
  std::mutex mutex_;
  std::mutex scan_mutex_;
  hw6_odom::ImuPreintegrator imu_preintegrator_;
  double last_imu_time_ = 0.0;
  bool have_imu_time_ = false;

  Eigen::Isometry3d last_lidar_pose_;
  Eigen::Vector3d last_lidar_velocity_ = Eigen::Vector3d::Zero();

  struct LocalFrame {
    Eigen::Isometry3d pose;
    std::shared_ptr<small_gicp::PointCloud> cloud;
  };
  std::deque<LocalFrame> local_frames_;
  small_gicp::Registration<small_gicp::GICPFactor, small_gicp::SerialReduction> registration_;

  rclcpp::CallbackGroup::SharedPtr imu_callback_group_;
  rclcpp::CallbackGroup::SharedPtr scan_callback_group_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pointcloud_subscription_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<OdometryNode>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
