#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "hw6_localization/odometry_model.hpp"

namespace hw6_odom {

/// 从上一帧雷达开始，把原始 IMU 测量积分成相对运动量。
struct ImuDelta {
  Eigen::Quaterniond delta_q = Eigen::Quaterniond::Identity();
  Eigen::Vector3d delta_v = Eigen::Vector3d::Zero();
  Eigen::Vector3d delta_p = Eigen::Vector3d::Zero();
  double dt = 0.0;
};

/// 简化版 IMU 预积分，不估计偏置：
///
///   dp(k+1) = dp(k) + dv(k) * dt + 0.5 * dR(k) * a * dt^2
///   dv(k+1) = dv(k) + dR(k) * a * dt
///   dq(k+1) = dq(k) * Exp(omega * dt)
class ImuPreintegrator {
public:
  void reset() { delta_ = ImuDelta(); }

  void integrate(const Eigen::Vector3d& gyro, const Eigen::Vector3d& acc, double dt) {
    if (dt <= 0.0) {
      return;
    }
    const Eigen::Matrix3d R = delta_.delta_q.toRotationMatrix();
    delta_.delta_p += delta_.delta_v * dt + 0.5 * R * acc * dt * dt;
    delta_.delta_v += R * acc * dt;

    const double angle = gyro.norm() * dt;
    if (angle > 1e-12) {
      const Eigen::Quaterniond dq(Eigen::AngleAxisd(angle, gyro.normalized()));
      delta_.delta_q = (delta_.delta_q * dq).normalized();
    }
    delta_.dt += dt;
  }

  const ImuDelta& delta() const { return delta_; }

  void setDelta(const ImuDelta& delta) { delta_ = delta; }

  /// 用上一帧的状态和预积分量，猜测当前帧相对上一帧的变换。
  /// 该变换把当前帧点云变到上一帧坐标系，可直接作为 GICP 初始值。
  Eigen::Isometry3d predictRelativePose(
      const Eigen::Matrix3d& previous_rotation,
      const Eigen::Vector3d& previous_velocity_world) const {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() = delta_.delta_q.toRotationMatrix();
    const Eigen::Vector3d gravity_world(0.0, 0.0, -kGravity);
    T.translation() = previous_rotation.transpose() * previous_velocity_world * delta_.dt +
                      0.5 * previous_rotation.transpose() * gravity_world * delta_.dt * delta_.dt +
                      delta_.delta_p;
    return T;
  }

private:
  ImuDelta delta_;
};

}  // namespace hw6_odom
