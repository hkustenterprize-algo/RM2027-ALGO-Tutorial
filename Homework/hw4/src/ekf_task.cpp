#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <Eigen/Dense>

using Vec5 = Eigen::Matrix<double, 5, 1>;
using Mat5 = Eigen::Matrix<double, 5, 5>;

// TODO(Task 01): 补全 5 维非线性状态转移函数 f(x, dt)
// 提示：照着讲义「11M 小巴转弯了」写出：
//   x_next(0) = x + v * cos(theta) * dt
//   x_next(1) = y + v * sin(theta) * dt
//   x_next(2) = v
//   x_next(3) = theta + omega * dt
//   x_next(4) = omega
Vec5 predictState(const Vec5& x, double dt) {
  Vec5 x_next = x;
  //(void)dt;
  // TODO: 在此填写你的实现
  x_next(0) = x(0) + x(2) * cos(x(3)) * dt;
  x_next(1) = x(1) + x(2) * sin(x(3)) * dt;
  x_next(2) = x(2);
  x_next(3) = x(3) + x(4) * dt;
  x_next(4) = x(4);

  return x_next;
}

// TODO(Task 02): 补全 5x5 状态转移雅可比矩阵 F_k = df/dx
// 提示：对照讲义中的 5x5 彩色偏导对照表，在单位阵基础上填入 5 个非零偏导项：
//   F(0, 2), F(0, 3), F(1, 2), F(1, 3), F(3, 4)
Mat5 computeJacobianF(const Vec5& x, double dt) {
  Mat5 F = Mat5::Identity();
  //(void)x;
  //(void)dt;
  // TODO: 在此填写你的实现
  F(0, 2) = cos(x(3)) * dt;
  F(0, 3) = -x(2) * sin(x(3)) *dt;
  F(1, 2) = sin(x(3)) * dt;
  F(1, 3) = x(2) * cos(x(3)) * dt;
  F(3, 4) = dt;

  return F;
}

Vec5 stepTruth(const Vec5& x, double dt) {
  Vec5 xn = x;
  xn(0) = x(0) + x(2) * std::cos(x(3)) * dt;
  xn(1) = x(1) + x(2) * std::sin(x(3)) * dt;
  xn(3) = x(3) + x(4) * dt;
  return xn;
}

int main() {
  constexpr double dt = 0.1;
  constexpr int steps = 120;

  std::mt19937 rng(42);
  std::normal_distribution<double> gps_noise(0.0, 0.35);

  Vec5 x_true;
  x_true << 0.0, 0.0, 4.0, 0.0, 0.28;

  Vec5 x_est;
  x_est << 0.3, -0.3, 3.0, 0.1, 0.0;
  Mat5 P = Mat5::Identity();
  P.diagonal() << 1.0, 1.0, 2.0, 0.5, 0.5;

  Mat5 Q = Mat5::Zero();
  Q.diagonal() << 0.01, 0.01, 0.05, 0.005, 0.02;

  Eigen::Matrix<double, 2, 5> H = Eigen::Matrix<double, 2, 5>::Zero();
  H(0, 0) = 1.0;
  H(1, 1) = 1.0;
  Eigen::Matrix2d R = Eigen::Matrix2d::Identity() * (0.35 * 0.35);

  std::filesystem::create_directories("output");
  std::ofstream ofs("output/ekf.csv");
  ofs << "t,true_x,true_y,gps_x,gps_y,est_x,est_y,true_theta,est_theta\n";

  double gps_sq_err = 0.0, ekf_sq_err = 0.0;
  for (int k = 0; k < steps; ++k) {
    const double t = k * dt;
    if (k == 60) x_true(4) = -0.25;
    x_true = stepTruth(x_true, dt);

    Eigen::Vector2d z(x_true(0) + gps_noise(rng), x_true(1) + gps_noise(rng));

    Mat5 F = computeJacobianF(x_est, dt);
    x_est = predictState(x_est, dt);
    P = F * P * F.transpose() + Q;

    Eigen::Vector2d y = z - H * x_est;
    Eigen::Matrix2d S = H * P * H.transpose() + R;
    Eigen::Matrix<double, 5, 2> K = P * H.transpose() * S.inverse();
    x_est = x_est + K * y;
    P = (Mat5::Identity() - K * H) * P;

    gps_sq_err += (z - x_true.head<2>()).squaredNorm();
    ekf_sq_err += (x_est.head<2>() - x_true.head<2>()).squaredNorm();

    ofs << std::fixed << std::setprecision(4)
        << t << "," << x_true(0) << "," << x_true(1) << ","
        << z(0) << "," << z(1) << ","
        << x_est(0) << "," << x_est(1) << ","
        << x_true(3) << "," << x_est(3) << "\n";
  }

  const double gps_rmse = std::sqrt(gps_sq_err / steps);
  const double ekf_rmse = std::sqrt(ekf_sq_err / steps);
  std::cout << "[Part 1 EKF] GPS 原始 RMSE: " << std::fixed << std::setprecision(3)
            << gps_rmse << " m  -->  EKF 滤波后 RMSE: " << ekf_rmse << " m"
            << (ekf_rmse < 0.32 ? "  [PASS]\n" : "  [TODO 未完成]\n");
  return 0;
}
