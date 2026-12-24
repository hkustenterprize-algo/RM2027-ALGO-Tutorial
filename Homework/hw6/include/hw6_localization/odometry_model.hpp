#pragma once

#include <cmath>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <esekfom/esekfom.hpp>

namespace hw6_odom {

using Vec3 = MTK::vect<3, double>;
using SO3 = MTK::SO3<double>;
using Measurement6 = MTK::vect<6, double>;

/// 状态按 (位置, 姿态, 线速度, 角速度, 线加速度) 排列。
/// 角速度和线加速度都在机体系下，IMU 测量值相当于这两个状态的观测。
MTK_BUILD_MANIFOLD(State,
  ((Vec3, pos))
  ((SO3, rot))
  ((Vec3, vel))
  ((Vec3, omg))
  ((Vec3, acc))
);

/// 本作业把 IMU 当作输出，过程模型不需要输入量。
struct Input {};

/// 过程噪声维度：3 轴角速度 + 3 轴线加速度。
constexpr int kProcessNoiseDim = 6;

/// 滤波器类型：状态流形、过程噪声维度、输入类型。
using Filter = esekfom::esekf<State, kProcessNoiseDim, Input>;
using Covariance = Filter::cov;

constexpr double kGravity = 9.81;

/// 状态方程（连续时间）：
///
///   p_dot   = v
///   R_dot   = R * hat(omega)
///   v_dot   = R * a + g,    g = (0, 0, -9.81)
///   omega_dot = 0
///   a_dot     = 0
///
/// IKFoM 会把这些导数按 x ⊕ dt * f(x) 的方式注入状态。
inline Eigen::Matrix<double, State::DIM, 1> processModel(State& s, const Input&) {
  Eigen::Matrix<double, State::DIM, 1> f = Eigen::Matrix<double, State::DIM, 1>::Zero();
  f.segment<3>(0) = s.vel;
  f.segment<3>(3) = s.omg;
  f.segment<3>(6) = s.rot * s.acc + Eigen::Vector3d(0.0, 0.0, -kGravity);
  return f;
}

/// f 对状态误差的雅可比。非零块为
///
///   d(p_dot)/d(v)       = I
///   d(R_dot)/d(omega)   = I
///   d(v_dot)/d(delta_R) = -R * hat(a)
///   d(v_dot)/d(a)       = R
inline Eigen::Matrix<double, State::DIM, State::DOF> processJacobian(State& s, const Input&) {
  Eigen::Matrix<double, State::DIM, State::DOF> J =
      Eigen::Matrix<double, State::DIM, State::DOF>::Zero();
  const Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
  J.block<3, 3>(0, 6) = I;
  J.block<3, 3>(3, 9) = I;
  J.block<3, 3>(6, 3) = -(s.rot * MTK::hat(s.acc));
  J.block<3, 3>(6, 12) = Eigen::Matrix3d(s.rot);
  return J;
}

/// 过程噪声主要作用在角速度和线加速度的随机游走上。
inline Eigen::Matrix<double, State::DIM, kProcessNoiseDim> processNoiseJacobian(State&, const Input&) {
  Eigen::Matrix<double, State::DIM, kProcessNoiseDim> W =
      Eigen::Matrix<double, State::DIM, kProcessNoiseDim>::Zero();
  const Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
  W.block<3, 3>(9, 0) = I;
  W.block<3, 3>(12, 3) = I;
  return W;
}

/// IMU 观测模型，按 [角速度; 线加速度] 排列。
inline Measurement6 imuMeasurement(State& s) {
  Measurement6 h;
  h.segment<3>(0) = s.omg;
  h.segment<3>(3) = s.acc;
  return h;
}

inline Eigen::Matrix<double, 6, State::DOF> imuMeasurementJacobian() {
  Eigen::Matrix<double, 6, State::DOF> H = Eigen::Matrix<double, 6, State::DOF>::Zero();
  const Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
  H.block<3, 3>(0, 9) = I;
  H.block<3, 3>(3, 12) = I;
  return H;
}

/// GICP 位姿观测模型。测量值为 [p_meas; 0]，
/// h(x) = [p_state; log(R_meas^T * R_state)]，
/// 这样 z - h 的旋转部分就是 log(R_state^T * R_meas)。
inline Measurement6 poseMeasurement(
    State& s, const Eigen::Vector3d& p_meas, const Eigen::Matrix3d& R_meas) {
  Measurement6 h;
  h.segment<3>(0) = s.pos;
  Eigen::AngleAxisd angle_axis(R_meas.transpose() * s.rot);
  h.segment<3>(3) = angle_axis.angle() * angle_axis.axis();
  return h;
}

/// 位姿测量对状态的雅可比。在小误差下位置和旋转部分都近似为单位阵。
inline Eigen::Matrix<double, 6, State::DOF> poseMeasurementJacobian() {
  Eigen::Matrix<double, 6, State::DOF> H = Eigen::Matrix<double, 6, State::DOF>::Zero();
  const Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
  H.block<3, 3>(0, 0) = I;
  H.block<3, 3>(3, 3) = I;
  return H;
}

}  // namespace hw6_odom
