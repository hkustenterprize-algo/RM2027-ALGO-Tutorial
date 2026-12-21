#include <Eigen/Dense>

#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <string>

namespace hw6_kf {

constexpr double pendulum_mass = 0.3;
constexpr double gravity_accel = 9.8;
constexpr double pendulum_length = 1.0;
constexpr double control_torque = 0.0;
constexpr double dt = 0.04;
constexpr int steps = 50;
constexpr int impulse_step = 25;
constexpr double impulse_rad_per_s = 1.0;

using MeasurementCovariance = Eigen::Matrix<double, 1, 1>;

// Q 的对角线元素；运行时可以用 --q-scale 缩放它们。
double process_noise_angle = 1e-4;
double process_noise_rate = 1e-3;

// 仿真中真正加入观测的高斯噪声标准差，和滤波器使用的 R 独立。
constexpr double true_measurement_noise_std = 0.03;

struct KalmanState {
    Eigen::Vector2d state;
    Eigen::Matrix2d covariance;
};

// State x = [angle from vertical, angular velocity].
double pendulum_acceleration(double angle) {
    const double inertia = pendulum_mass * pendulum_length * pendulum_length;
    const double gravity_torque =
        -pendulum_mass * gravity_accel * pendulum_length * std::sin(angle);
    return (control_torque + gravity_torque) / inertia;
}

// Leapfrog (velocity Verlet) integration of the nonlinear pendulum.
void leapfrog_step(Eigen::Vector2d& state) {
    const double omega_half = state[1] + 0.5 * pendulum_acceleration(state[0]) * dt;
    state[0] += omega_half * dt;
    state[1] = omega_half + 0.5 * pendulum_acceleration(state[0]) * dt;
}

KalmanState kalmanUpdate(const KalmanState& old_state,
                         double observed_angle,
                         const MeasurementCovariance& measurement_covariance) {
    // TODO: EKF
    // 1. Predict with the pendulum model linearized at old_state, and propagate
    //    the covariance with Q.
    // 2. Measurement: z = observed_angle, H = [1, 0], R = measurement_covariance.
    // 3. Compute the Kalman gain and update state and covariance.
    (void)observed_angle;
    (void)measurement_covariance;
    return old_state;
}

KalmanState kalmanUpdateLinearizedAroundVertical(const KalmanState& old_state,
                                                  double observed_angle,
                                                  const MeasurementCovariance& measurement_covariance) {
    // TODO: plain KF
    // Linearize once about the vertical (theta = 0): sin(theta) ~ theta, so the
    // state transition matrix F is constant. Then do the same measurement update.
    (void)observed_angle;
    (void)measurement_covariance;
    return old_state;
}

}  // namespace hw6_kf

int main(int argc, char** argv) {
    using namespace hw6_kf;

    double q_scale = 1.0;
    double r_scale = 1.0;
    bool apply_impulse = false;
    for (int i = 1; i < argc; ++i) {
        const std::string argument = argv[i];
        if (argument == "--q-scale" && i + 1 < argc) {
            q_scale = std::stod(argv[++i]);
        } else if (argument == "--r-scale" && i + 1 < argc) {
            r_scale = std::stod(argv[++i]);
        } else if (argument == "--impulse") {
            apply_impulse = true;
        } else {
            std::cerr << "Usage: " << argv[0]
                      << " [--q-scale S] [--r-scale S] [--impulse]"
                      << "  (--r-scale only scales the KF's R)\n";
            return 1;
        }
    }
    double filter_measurement_variance = 0.03 * 0.03;
    process_noise_angle *= q_scale;
    process_noise_rate *= q_scale;
    filter_measurement_variance *= r_scale;
    MeasurementCovariance measurement_covariance;
    measurement_covariance << filter_measurement_variance;

    Eigen::Vector2d true_state(0.25, 0.0);  // rest, 0.25 rad from vertical
    KalmanState estimate;
    estimate.state = true_state;
    estimate.covariance.setZero();
    estimate.covariance.diagonal() << 0.01, 0.02;
    KalmanState vertical_estimate = estimate;

    std::mt19937 rng(42);
    std::normal_distribution<double> angle_noise(0.0, true_measurement_noise_std);

    std::ofstream csv("pendulum_kf_log.csv");
    if (!csv) {
        std::cerr << "Failed to open pendulum_kf_log.csv\n";
        return 1;
    }
    csv << "step,time,true_angle,true_omega,observed_angle,"
           "estimated_angle,estimated_omega,cov_angle,cov_omega,"
           "vertical_kf_angle,vertical_kf_omega,vertical_kf_cov_angle,"
           "vertical_kf_cov_omega,impulse\n";
    csv << std::setprecision(9);

    for (int step = 0; step < steps; ++step) {
        leapfrog_step(true_state);
        const bool impulse_now = apply_impulse && (step + 1 == impulse_step);
        if (impulse_now) {
            true_state[1] += impulse_rad_per_s;
            std::cout << "[impulse at step " << impulse_step
                      << ": omega += " << impulse_rad_per_s << " rad/s]\n";
        }
        const double observed_angle = true_state[0] + angle_noise(rng);
        estimate = kalmanUpdate(estimate, observed_angle, measurement_covariance);
        vertical_estimate =
            kalmanUpdateLinearizedAroundVertical(vertical_estimate, observed_angle,
                                                 measurement_covariance);

        std::cout << "step " << (step + 1)
                  << "  true [" << true_state.transpose() << "]"
                  << "  EKF [" << estimate.state.transpose() << "]"
                  << "  vertical KF [" << vertical_estimate.state.transpose() << "]"
                  << "  cov EKF [" << estimate.covariance(0, 0) << ", "
                  << estimate.covariance(1, 1) << "]"
                  << "  cov vertical [" << vertical_estimate.covariance(0, 0) << ", "
                  << vertical_estimate.covariance(1, 1) << "]\n";

        csv << (step + 1) << "," << (step + 1) * dt << ","
            << true_state[0] << "," << true_state[1] << ","
            << observed_angle << ","
            << estimate.state[0] << "," << estimate.state[1] << ","
            << estimate.covariance(0, 0) << "," << estimate.covariance(1, 1) << ","
            << vertical_estimate.state[0] << "," << vertical_estimate.state[1] << ","
            << vertical_estimate.covariance(0, 0) << ","
            << vertical_estimate.covariance(1, 1) << ","
            << (impulse_now ? 1 : 0) << "\n";
    }

    std::cout << "\nSaved log -> pendulum_kf_log.csv\n"
              << "Run 'python3 plot_pendulum_kf.py' to plot the estimates against the true state.\n";
    return 0;
}
