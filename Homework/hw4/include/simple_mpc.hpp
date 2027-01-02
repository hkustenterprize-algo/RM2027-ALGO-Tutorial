#pragma once

#include <algorithm>
#include <cmath>
#include <vector>
#include <Eigen/Dense>

namespace hw4 {

struct MPCConfig {
  int N = 20;             // 预测步数（Receding Horizon 长度）
  double dt = 0.1;        // 单步时间间隔 (s)
  double q_pos = 10.0;    // 位置误差权重 Q_p
  double q_vel = 5.0;     // 速度误差权重 Q_v
  double r_acc = 0.5;     // 加速度大小惩罚 R
  double r_dacc = 1.0;    // 加速度突变惩罚 R_delta（平滑项）
  double v_max = 6.0;     // 最大速度物理红线 (m/s)
  double a_max = 3.0;     // 最大加减速物理红线 (m/s^2)
};

// 极简一维小车带约束 MPC 求解器（纯 Eigen，零第三方依赖）
// 状态 x = [p, v]^T，控制量 u = a（加速度），满足 |u_k| <= a_max
class SimpleMPCSolver {
 public:
  explicit SimpleMPCSolver(const MPCConfig& cfg) : cfg_(cfg) { buildPredictionMatrices(); }

  // 给定当前状态 x0 = [p0, v0]、未来 N 步目标参考 x_ref（大小 N，每项为 [p_ref, v_ref]）
  // 以及上一周期实际执行的加速度 u_prev，返回未来 N 步最优加速度序列 U*
  Eigen::VectorXd solve(const Eigen::Vector2d& x0,
                        const std::vector<Eigen::Vector2d>& x_ref,
                        double u_prev = 0.0) const {
    const int N = cfg_.N;
    Eigen::VectorXd X_ref(2 * N);
    for (int k = 0; k < N; ++k) {
      const auto& ref = (k < static_cast<int>(x_ref.size())) ? x_ref[k] : x_ref.back();
      X_ref(2 * k) = ref(0);
      X_ref(2 * k + 1) = ref(1);
    }

    // 目标函数: J(U) = 0.5 * U^T H U + g^T U + const
    // 其中 X = Sx * x0 + Su * U
    Eigen::VectorXd e0 = Sx_ * x0 - X_ref;  // 2N
    Eigen::VectorXd g = Su_.transpose() * (Q_diag_.asDiagonal() * e0);

    // 加上加速度突变项 r_dacc * (u_0 - u_prev)^2 对线性项的贡献
    g(0) -= cfg_.r_dacc * u_prev;

    // 使用 Nesterov 加速投影梯度法解凸二次规划 min 0.5 U^T H U + g^T U, s.t. |U_k| <= a_max
    Eigen::VectorXd u = Eigen::VectorXd::Zero(N);
    Eigen::VectorXd y = u;
    const double step = 1.0 / lip_;
    for (int iter = 0; iter < 150; ++iter) {
      Eigen::VectorXd grad = H_ * y + g;
      Eigen::VectorXd u_next = y - step * grad;
      for (int k = 0; k < N; ++k) {
        u_next(k) = std::clamp(u_next(k), -cfg_.a_max, cfg_.a_max);
      }
      const double beta = static_cast<double>(iter) / (iter + 3.0);
      y = u_next + beta * (u_next - u);
      u = u_next;
    }
    return u;
  }

 private:
  void buildPredictionMatrices() {
    const int N = cfg_.N;
    const double dt = cfg_.dt;

    Eigen::Matrix2d A;
    A << 1.0, dt,
         0.0, 1.0;
    Eigen::Vector2d B(0.5 * dt * dt, dt);

    Sx_ = Eigen::MatrixXd::Zero(2 * N, 2);
    Su_ = Eigen::MatrixXd::Zero(2 * N, N);

    Eigen::Matrix2d A_pow = Eigen::Matrix2d::Identity();
    for (int k = 0; k < N; ++k) {
      A_pow = A * A_pow;
      Sx_.block<2, 2>(2 * k, 0) = A_pow;
      Eigen::Matrix2d A_j = Eigen::Matrix2d::Identity();
      for (int j = k; j >= 0; --j) {
        Su_.block<2, 1>(2 * k, j) = A_j * B;
        A_j = A * A_j;
      }
    }

    Q_diag_ = Eigen::VectorXd(2 * N);
    for (int k = 0; k < N; ++k) {
      Q_diag_(2 * k) = cfg_.q_pos;
      Q_diag_(2 * k + 1) = cfg_.q_vel;
    }

    // 构造差分矩阵 D，使 ||D U||^2 = u_0^2 + sum_{k=1}^{N-1} (u_k - u_{k-1})^2
    Eigen::MatrixXd D = Eigen::MatrixXd::Zero(N, N);
    D(0, 0) = 1.0;
    for (int k = 1; k < N; ++k) {
      D(k, k) = 1.0;
      D(k, k - 1) = -1.0;
    }

    H_ = Su_.transpose() * Q_diag_.asDiagonal() * Su_
         + cfg_.r_acc * Eigen::MatrixXd::Identity(N, N)
         + cfg_.r_dacc * (D.transpose() * D);

    // 计算最大特征值作为 Lipschitz 常数，保证步长严格收敛
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> es(H_);
    lip_ = std::max(1e-6, es.eigenvalues().maxCoeff());
  }

  MPCConfig cfg_;
  Eigen::MatrixXd Sx_;
  Eigen::MatrixXd Su_;
  Eigen::VectorXd Q_diag_;
  Eigen::MatrixXd H_;
  double lip_ = 1.0;
};

}  // namespace hw4
