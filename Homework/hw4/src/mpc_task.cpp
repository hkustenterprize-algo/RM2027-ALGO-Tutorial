#include <Eigen/Dense>
#include <Eigen/src/Core/Matrix.h>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include "simple_mpc.hpp"

int main(int argc, char **argv) {
  // 注意：默认参数是故意没调好的“短视”配置（N=4），直接跑会刹车太晚冲过停车线！
  // 请在完成 Task 03 后，通过命令行参数（或修改这里）自己动手把参数调到
  // [PASS]。
  hw4::MPCConfig cfg;
  std::string tag = "tuned";

  for (int i = 1; i + 1 < argc; ++i) {
    std::string k = argv[i];
    if (k == "--N")
      cfg.N = std::stoi(argv[++i]);
    else if (k == "--q_pos")
      cfg.q_pos = std::stod(argv[++i]);
    else if (k == "--q_vel")
      cfg.q_vel = std::stod(argv[++i]);
    else if (k == "--r_acc")
      cfg.r_acc = std::stod(argv[++i]);
    else if (k == "--r_dacc")
      cfg.r_dacc = std::stod(argv[++i]);
    else if (k == "--tag")
      tag = argv[++i];
  }

  constexpr double p_target = 10.0;
  constexpr double v_cruise = 5.0;
  constexpr int sim_steps = 60;

  hw4::SimpleMPCSolver solver(cfg);
  Eigen::Vector2d x_cur(0.0, v_cruise);
  double u_prev = 0.0;

  std::filesystem::create_directories("output");
  std::ofstream ofs("output/mpc_" + tag + ".csv");
  ofs << "t,p,v,a,p_ref\n";

  double max_pos = 0.0;
  for (int k = 0; k < sim_steps; ++k) {
    const double t = k * cfg.dt;
    const double p_ref_now = std::min(p_target, v_cruise * t);

    // TODO(Task 03): 补全 MPC 滚动时域闭环（约 8 行代码）
    // 1. 构造未来 cfg.N 步目标参考序列 x_ref（前 1.75 秒以 v_cruise=5 m/s
    // 巡航，进入刹车区后减速，目标停在 10 m）：
    //    对 j = 0 .. cfg.N - 1:
    //      double t_future = (k + j + 1) * cfg.dt;
    //      double p_ref_j  = std::min(p_target, v_cruise * t_future);
    //      double v_ref_j  = (t_future < 1.75) ? v_cruise : 0.0;
    //      x_ref[j] = Eigen::Vector2d(p_ref_j, v_ref_j);
    // 2. 调用 solver.solve(x_cur, x_ref, u_prev) 求出未来 N 步最优加速度序列
    // u_seq
    // 3. 体现 Receding Horizon：只取第一步 u_seq(0) 并用 std::clamp 限幅到
    // [-cfg.a_max, cfg.a_max] 赋给 u0
    double u0 = 0.0;
    std::vector<Eigen::Vector2d> x_ref(cfg.N);
    // TODO: 在此填写你的实现
    for (int j = 0; j < cfg.N - 1; j++) {
      double t_future = (k + j + 1) * cfg.dt;
      double p_ref_j = std::min(p_target, v_cruise * t_future);
      double v_ref_j = (t_future < 1.75) ? v_cruise : 0.0;
      x_ref[j] = Eigen::Vector2d(p_ref_j, v_ref_j);
    }
    auto u_seq = solver.solve(x_cur, x_ref, u_prev);
    u0 = std::clamp(u_seq(0), -cfg.a_max, cfg.a_max);

    ofs << std::fixed << std::setprecision(4) << t << "," << x_cur(0) << ","
        << x_cur(1) << "," << u0 << "," << p_ref_now << "\n";

    x_cur(0) += x_cur(1) * cfg.dt + 0.5 * u0 * cfg.dt * cfg.dt;
    x_cur(1) = std::clamp(x_cur(1) + u0 * cfg.dt, -cfg.v_max, cfg.v_max);
    u_prev = u0;
    max_pos = std::max(max_pos, x_cur(0));
  }

  const double overshoot = std::max(0.0, max_pos - p_target);
  const double final_err = std::abs(x_cur(0) - p_target);
  const double final_v = std::abs(x_cur(1));
  const bool pass = (final_err < 0.15 && final_v < 0.15 && overshoot < 0.25);
  std::cout << "[Part 2 MPC] N=" << cfg.N << ", q_pos=" << cfg.q_pos
            << ", q_vel=" << cfg.q_vel << ", r_acc=" << cfg.r_acc
            << "  -->  最终位置: " << std::fixed << std::setprecision(3)
            << x_cur(0) << " m, 最终速度: " << x_cur(1)
            << " m/s, 超调: " << overshoot << " m"
            << (pass ? "  [PASS]\n" : "  [未达标：继续调参或观察翻车现象]\n");
  return 0;
}
