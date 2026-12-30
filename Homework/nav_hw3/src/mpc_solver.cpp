#include "nav_hw3_mpc_controller/mpc_solver.hpp"

#include <osqp.h>

#include <Eigen/Sparse>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <vector>

namespace nav_hw3_mpc_controller {

namespace {

using Triplet = Eigen::Triplet<double>;

// 把 Eigen 稀疏矩阵复制成 OSQP 使用的 CSC 格式。返回的 CSC 对象只借用
// 传入的向量，因此这些向量必须比它存活更久。
csc toCsc(const Eigen::SparseMatrix<double> &matrix,
          std::vector<c_int> &column_pointers, std::vector<c_int> &row_indices,
          std::vector<c_float> &values) {
  const int rows = static_cast<int>(matrix.rows());
  const int cols = static_cast<int>(matrix.cols());
  const int nonzeros = static_cast<int>(matrix.nonZeros());

  column_pointers.resize(static_cast<size_t>(cols) + 1);
  row_indices.resize(static_cast<size_t>(nonzeros));
  values.resize(static_cast<size_t>(nonzeros));

  for (int col = 0; col <= cols; ++col) {
    column_pointers[static_cast<size_t>(col)] =
        static_cast<c_int>(matrix.outerIndexPtr()[col]);
  }
  for (int index = 0; index < nonzeros; ++index) {
    row_indices[static_cast<size_t>(index)] =
        static_cast<c_int>(matrix.innerIndexPtr()[index]);
    values[static_cast<size_t>(index)] =
        static_cast<c_float>(matrix.valuePtr()[index]);
  }

  csc matrix_csc;
  matrix_csc.nzmax = nonzeros;
  matrix_csc.m = rows;
  matrix_csc.n = cols;
  matrix_csc.p = column_pointers.data();
  matrix_csc.i = row_indices.data();
  matrix_csc.x = values.data();
  matrix_csc.nz = -1; // -1 表示 CSC 矩阵，而不是三元组矩阵。
  return matrix_csc;
}

} // namespace

MpcSolver::MpcSolver(const MpcConfig &config) : config_(config) {}

void MpcSolver::computeDynamics(
    Eigen::Matrix<double, kStateDim, kStateDim> &A,
    Eigen::Matrix<double, kStateDim, kControlDim> &B) const {
  // ==========================================================================
  // TODO(学生) 任务 1：填写系统模型。
  //
  // 状态 x = [p_x, p_y, theta, v_x^W, v_y^W, omega]^T，
  // 控制 u = [a_x^W, a_y^W, alpha]^T，采样周期 dt = config_.dt。
  // 离散模型 x_{k+1} = A x_k + B u_k 的方程是：
  //
  //   p_{x,k+1} = p_{x,k} + v_{x,k}^{W} * dt + 0.5 * a_{x,k}^{W} * dt^2
  //   p_{y,k+1} = p_{y,k} + v_{y,k}^{W} * dt + 0.5 * a_{y,k}^{W} * dt^2
  //   theta_{k+1} = theta_{k} + omega_{k} * dt + 0.5 * alpha_{k} * dt^2
  //   v_{x,k+1}^{W} = v_{x,k}^{W} + a_{x,k}^{W} * dt
  //   v_{y,k+1}^{W} = v_{y,k}^{W} + a_{y,k}^{W} * dt
  //   omega_{k+1} = omega_{k} + alpha_{k} * dt
  //
  // 请把这些方程翻译成 A（状态转移矩阵，6x6）和 B（输入矩阵，6x3）。
  // 其余部分（构造 QP、约束、调用 OSQP）已经由脚手架完成，不需要修改。
  // ==========================================================================
  // 下面的占位实现让助教提供的代码在未完成时也能编译，但没有实现模型。
  (void)config_;
  A.setIdentity();
  B.setZero();
  A(0, 3) = config_.dt;
  A(1, 4) = config_.dt;
  A(2, 5) = config_.dt;

  B(0, 0) = 0.5 * config_.dt * config_.dt;
  B(1, 1) = 0.5 * config_.dt * config_.dt;
  B(2, 2) = 0.5 * config_.dt * config_.dt;
  B(3, 0) = config_.dt;
  B(4, 1) = config_.dt;
  B(5, 2) = config_.dt;
}

bool MpcSolver::solve(const StateVector &current_state,
                      const std::vector<StateVector> &reference_states,
                      const std::vector<ControlVector> &reference_controls,
                      Eigen::Vector3d &command_world, double &solve_time) {
  solve_time = 0.0;
  const int horizon = config_.horizon;
  if (horizon < 1) {
    return false;
  }
  if (static_cast<int>(reference_states.size()) < horizon + 1 ||
      static_cast<int>(reference_controls.size()) < horizon) {
    return false;
  }

  Eigen::Matrix<double, kStateDim, kStateDim> A_dyn;
  Eigen::Matrix<double, kStateDim, kControlDim> B_dyn;
  computeDynamics(A_dyn, B_dyn);

  // 决策变量：
  //   z = [X_0, X_1, ..., X_N, U_0, U_1, ..., U_{N-1}]
  // 其中 X_k 属于 R^6（k = 0..N），U_k 属于 R^3（k = 0..N-1）。
  const int state_offset = 0;
  const int control_offset = kStateDim * (horizon + 1);
  const int num_variables = control_offset + kControlDim * horizon;
  const int num_constraints =
      kStateDim + kStateDim * horizon + 3 * horizon + kControlDim * horizon;

  auto xIndex = [&](int k, int i) { return state_offset + k * kStateDim + i; };
  auto uIndex = [&](int k, int i) {
    return control_offset + k * kControlDim + i;
  };

  const double Q_diag[kStateDim] = {config_.q_x,     config_.q_y,
                                    config_.q_theta, config_.q_vx,
                                    config_.q_vy,    config_.q_omega};
  const double R_diag[kControlDim] = {config_.r_ax, config_.r_ay,
                                      config_.r_alpha};

  // 由于 Q 和 R 都是对角矩阵，P 也是对角矩阵。OSQP 只需要 P 的上三角部分。
  std::vector<Triplet> p_triplets;
  p_triplets.reserve(static_cast<size_t>(num_variables));
  std::vector<double> q =
      std::vector<double>(static_cast<size_t>(num_variables), 0.0);

  for (int k = 0; k <= horizon; ++k) {
    for (int i = 0; i < kStateDim; ++i) {
      const int index = xIndex(k, i);
      p_triplets.emplace_back(index, index, 2.0 * Q_diag[i]);
      q[static_cast<size_t>(index)] = -2.0 * Q_diag[i] * reference_states[k](i);
    }
  }
  for (int k = 0; k < horizon; ++k) {
    for (int i = 0; i < kControlDim; ++i) {
      const int index = uIndex(k, i);
      p_triplets.emplace_back(index, index, 2.0 * R_diag[i]);
      q[static_cast<size_t>(index)] =
          -2.0 * R_diag[i] * reference_controls[k](i);
    }
  }

  Eigen::SparseMatrix<double> P(num_variables, num_variables);
  P.setFromTriplets(p_triplets.begin(), p_triplets.end());
  P.makeCompressed();

  std::vector<Triplet> a_triplets;
  a_triplets.reserve(
      static_cast<size_t>(kStateDim * (kStateDim + kControlDim + 1) * horizon +
                          4 * (3 * horizon) + 3 * horizon));
  std::vector<double> lower =
      std::vector<double>(static_cast<size_t>(num_constraints), 0.0);
  std::vector<double> upper =
      std::vector<double>(static_cast<size_t>(num_constraints), 0.0);

  int row = 0;

  // 初始状态：X_0 = current_state。
  for (int i = 0; i < kStateDim; ++i) {
    a_triplets.emplace_back(row, xIndex(0, i), 1.0);
    lower[static_cast<size_t>(row)] = current_state(i);
    upper[static_cast<size_t>(row)] = current_state(i);
    ++row;
  }

  // 动力学：X_{k+1} - A X_k - B U_k = 0。
  for (int k = 0; k < horizon; ++k) {
    for (int i = 0; i < kStateDim; ++i) {
      a_triplets.emplace_back(row, xIndex(k + 1, i), 1.0);
      for (int j = 0; j < kStateDim; ++j) {
        if (std::abs(A_dyn(i, j)) > 1e-12) {
          a_triplets.emplace_back(row, xIndex(k, j), -A_dyn(i, j));
        }
      }
      for (int j = 0; j < kControlDim; ++j) {
        if (std::abs(B_dyn(i, j)) > 1e-12) {
          a_triplets.emplace_back(row, uIndex(k, j), -B_dyn(i, j));
        }
      }
      lower[static_cast<size_t>(row)] = 0.0;
      upper[static_cast<size_t>(row)] = 0.0;
      ++row;
    }
  }

  // X_1 ... X_N 的状态速度约束。X_0 已由初始状态约束固定，不需要重复约束。
  for (int k = 1; k <= horizon; ++k) {
    for (int i = 3; i < 6; ++i) {
      const double limit =
          (i == 5) ? config_.max_angular_velocity : config_.max_linear_velocity;
      a_triplets.emplace_back(row, xIndex(k, i), 1.0);
      lower[static_cast<size_t>(row)] = -limit;
      upper[static_cast<size_t>(row)] = limit;
      ++row;
    }
  }

  // U_0 ... U_{N-1} 的控制加速度约束。
  for (int k = 0; k < horizon; ++k) {
    for (int i = 0; i < kControlDim; ++i) {
      const double limit = (i == 2) ? config_.max_angular_acceleration
                                    : config_.max_linear_acceleration;
      a_triplets.emplace_back(row, uIndex(k, i), 1.0);
      lower[static_cast<size_t>(row)] = -limit;
      upper[static_cast<size_t>(row)] = limit;
      ++row;
    }
  }

  Eigen::SparseMatrix<double> A_constraints(num_constraints, num_variables);
  A_constraints.setFromTriplets(a_triplets.begin(), a_triplets.end());
  A_constraints.makeCompressed();

  std::vector<c_int> p_pointers, p_indices, a_pointers, a_indices;
  std::vector<c_float> p_values, a_values;
  csc P_csc = toCsc(P, p_pointers, p_indices, p_values);
  csc A_csc = toCsc(A_constraints, a_pointers, a_indices, a_values);

  std::vector<c_float> q_c(q.begin(), q.end());
  std::vector<c_float> lower_c(lower.begin(), lower.end());
  std::vector<c_float> upper_c(upper.begin(), upper.end());

  OSQPData data;
  data.n = num_variables;
  data.m = num_constraints;
  data.P = &P_csc;
  data.A = &A_csc;
  data.q = q_c.data();
  data.l = lower_c.data();
  data.u = upper_c.data();

  OSQPSettings settings;
  osqp_set_default_settings(&settings);
  settings.verbose = 0;
  settings.max_iter = 400;
  settings.eps_abs = 1e-4;
  settings.eps_rel = 1e-4;
  settings.polish = 1;

  OSQPWorkspace *workspace = nullptr;
  const c_int setup_status = osqp_setup(&workspace, &data, &settings);
  if (setup_status != 0 || workspace == nullptr) {
    return false;
  }

  const auto start_time = std::chrono::steady_clock::now();
  const c_int solve_status = osqp_solve(workspace);
  const auto end_time = std::chrono::steady_clock::now();
  solve_time = std::chrono::duration<double>(end_time - start_time).count();

  bool success = false;
  if (solve_status == 0 && workspace->info != nullptr &&
      (workspace->info->status_val == OSQP_SOLVED ||
       workspace->info->status_val == OSQP_SOLVED_INACCURATE) &&
      workspace->solution != nullptr && workspace->solution->x != nullptr) {
    const c_float *solution = workspace->solution->x;
    command_world[0] = static_cast<double>(solution[xIndex(1, 3)]);
    command_world[1] = static_cast<double>(solution[xIndex(1, 4)]);
    command_world[2] = static_cast<double>(solution[xIndex(1, 5)]);
    success = true;
  }

  osqp_cleanup(workspace);
  return success;
}

} // namespace nav_hw3_mpc_controller
