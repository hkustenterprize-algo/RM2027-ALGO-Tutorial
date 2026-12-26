#ifndef HW8_MPC_CONTROLLER__MPC_SOLVER_HPP_
#define HW8_MPC_CONTROLLER__MPC_SOLVER_HPP_

#include <Eigen/Core>

#include <vector>

namespace nav_hw3_mpc_controller
{

// 状态：
//   x = [p_x, p_y, theta, v_x^W, v_y^W, omega]^T
// 其中 p 是 map 系下的位置，theta 是朝向，v^W 是世界系（map 系）下的
// 速度，omega 是偏航角速度。
constexpr int kStateDim = 6;

// 控制：
//   u = [a_x^W, a_y^W, alpha]^T
// 其中 a^W 是世界系下的平移加速度，alpha 是角加速度。
constexpr int kControlDim = 3;

using StateVector = Eigen::Matrix<double, kStateDim, 1>;
using ControlVector = Eigen::Matrix<double, kControlDim, 1>;

struct MpcConfig
{
  int horizon = 20;
  double dt = 0.1;

  double desired_linear_vel = 0.6;
  double max_linear_velocity = 0.9;
  double max_angular_velocity = 1.5;
  double max_linear_acceleration = 1.5;
  double max_angular_acceleration = 3.0;

  // 状态与控制代价函数为
  //   sum_k (X_k - X_ref,k)^T Q (X_k - X_ref,k)
  //   + sum_k (U_k - U_ref,k)^T R (U_k - U_ref,k).
  double q_x = 25.0;
  double q_y = 25.0;
  double q_theta = 1.0;
  double q_vx = 1.0;
  double q_vy = 1.0;
  double q_omega = 0.1;
  double r_ax = 0.05;
  double r_ay = 0.05;
  double r_alpha = 0.05;
};

// 基于 OSQP 的 MPC 求解器。
//
// mpc_solver.cpp 中的脚手架负责构造整个 QP（代价、初始条件、动力学、
// 速度和加速度约束）并调用 OSQP。留给学生的唯一部分是
// MpcSolver::computeDynamics()。
class MpcSolver
{
public:
  explicit MpcSolver(const MpcConfig & config);

  // 针对当前状态和参考轨迹求解 MPC 问题。
  // 求解成功时，command_world 返回第一步预测的世界系速度指令：
  // [v_x^W, v_y^W, omega]^T。
  bool solve(
    const StateVector & current_state,
    const std::vector<StateVector> & reference_states,
    const std::vector<ControlVector> & reference_controls,
    Eigen::Vector3d & command_world,
    double & solve_time);

  void setConfig(const MpcConfig & config) {config_ = config;}
  const MpcConfig & config() const {return config_;}

private:
  // 填写离散模型 x_{k+1} = A x_k + B u_k 的 A 和 B。
  void computeDynamics(
    Eigen::Matrix<double, kStateDim, kStateDim> & A,
    Eigen::Matrix<double, kStateDim, kControlDim> & B) const;

  MpcConfig config_;
};

}  // 命名空间 nav_hw3_mpc_controller

#endif  // HW8_MPC_CONTROLLER__MPC_SOLVER_HPP_
