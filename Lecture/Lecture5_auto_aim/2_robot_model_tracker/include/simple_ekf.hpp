#pragma once
// 精简自 RM2027-RV math_tools::EKF（保留通用模板、解析/数值差分雅可比与 NIS 计算）

#include <Eigen/Dense>
#include <cmath>
#include <functional>
#include <stdexcept>

namespace rm_tuto {

inline double normalizeAngle(double angle) {
    while (angle > M_PI) angle -= 2.0 * M_PI;
    while (angle < -M_PI) angle += 2.0 * M_PI;
    return angle;
}

template <int StateSize, int MeasurementSize>
struct EKFConfig {
    Eigen::Matrix<double, StateSize, StateSize> P = Eigen::Matrix<double, StateSize, StateSize>::Identity();
    Eigen::Matrix<double, StateSize, StateSize> Q = Eigen::Matrix<double, StateSize, StateSize>::Identity() * 0.01;
    Eigen::Matrix<double, MeasurementSize, MeasurementSize> R =
        Eigen::Matrix<double, MeasurementSize, MeasurementSize>::Identity() * 0.1;
};

template <int StateSize, int MeasurementSize>
class SimpleEKF {
public:
    using StateVector = Eigen::Matrix<double, StateSize, 1>;
    using StateMatrix = Eigen::Matrix<double, StateSize, StateSize>;
    using MeasurementVector = Eigen::Matrix<double, MeasurementSize, 1>;
    using MeasurementMatrix = Eigen::Matrix<double, MeasurementSize, MeasurementSize>;
    using MeasurementJacobian = Eigen::Matrix<double, MeasurementSize, StateSize>;
    using KalmanGain = Eigen::Matrix<double, StateSize, MeasurementSize>;

    using FFunc = std::function<StateVector(const StateVector &, double)>;
    using HFunc = std::function<MeasurementVector(const StateVector &)>;
    using FJacFunc = std::function<StateMatrix(const StateVector &, double)>;
    using HJacFunc = std::function<MeasurementJacobian(const StateVector &)>;

    SimpleEKF(FFunc f, HFunc h, FJacFunc f_jac = nullptr, HJacFunc h_jac = nullptr)
        : f_(std::move(f)), h_(std::move(h)), f_jac_(std::move(f_jac)), h_jac_(std::move(h_jac)) {}

    void init(const StateVector &x0, const EKFConfig<StateSize, MeasurementSize> &cfg) {
        x_ = x0;
        P_ = cfg.P;
        Q_ = cfg.Q;
        R_ = cfg.R;
        initialized_ = true;
    }

    void predict(double dt) {
        if (!initialized_) throw std::runtime_error("SimpleEKF not initialized");
        StateMatrix F_k = computeTransitionJacobian(x_, dt);
        x_ = f_(x_, dt);
        P_ = F_k * P_ * F_k.transpose() + Q_ * dt;
    }

    double update(const MeasurementVector &z) {
        if (!initialized_) throw std::runtime_error("SimpleEKF not initialized");
        MeasurementVector z_pred = h_(x_);
        MeasurementVector y = z - z_pred;
        MeasurementJacobian H_k = computeMeasurementJacobian(x_);

        MeasurementMatrix S = H_k * P_ * H_k.transpose() + R_;
        KalmanGain K = P_ * H_k.transpose() * S.inverse();

        x_ = x_ + K * y;
        P_ = (StateMatrix::Identity() - K * H_k) * P_;

        last_nis_ = y.transpose() * S.inverse() * y;
        return last_nis_;
    }

    void setMeasurementFunc(HFunc h) { h_ = std::move(h); }
    void setMeasurementJacobianFunc(HJacFunc h_jac) { h_jac_ = std::move(h_jac); }
    void setProcessNoise(const StateMatrix &Q) { Q_ = Q; }
    void setMeasurementNoise(const MeasurementMatrix &R) { R_ = R; }

    const StateVector &getState() const { return x_; }
    void setState(const StateVector &x) { x_ = x; }
    double getLastNIS() const { return last_nis_; }

private:
    StateMatrix computeTransitionJacobian(const StateVector &x, double dt) const {
        if (f_jac_) return f_jac_(x, dt);
        const double eps = 1e-6;
        StateMatrix F = StateMatrix::Zero();
        for (int j = 0; j < StateSize; ++j) {
            StateVector xp = x, xm = x;
            xp(j) += eps;
            xm(j) -= eps;
            F.col(j) = (f_(xp, dt) - f_(xm, dt)) / (2.0 * eps);
        }
        return F;
    }

    MeasurementJacobian computeMeasurementJacobian(const StateVector &x) const {
        if (h_jac_) return h_jac_(x);
        const double eps = 1e-6;
        MeasurementJacobian H = MeasurementJacobian::Zero();
        for (int j = 0; j < StateSize; ++j) {
            StateVector xp = x, xm = x;
            xp(j) += eps;
            xm(j) -= eps;
            H.col(j) = (h_(xp) - h_(xm)) / (2.0 * eps);
        }
        return H;
    }

    StateVector x_ = StateVector::Zero();
    StateMatrix P_ = StateMatrix::Identity();
    StateMatrix Q_ = StateMatrix::Identity() * 0.01;
    MeasurementMatrix R_ = MeasurementMatrix::Identity() * 0.1;
    FFunc f_;
    HFunc h_;
    FJacFunc f_jac_;
    HJacFunc h_jac_;
    bool initialized_ = false;
    double last_nis_ = 0.0;
};

}  // namespace rm_tuto
