#pragma once
// 复用自 Lecture5 / HW5（精简自 RM2027-RV math_tools::EKF）
// 支持通用模板维度、解析/中心数值差分雅可比与 NIS（归一化新息平方）计算

#include <Eigen/Dense>
#include <cmath>
#include <functional>
#include <stdexcept>

namespace rm_capstone {

template <int StateSize, int MeasurementSize>
struct EKFConfig {
    Eigen::Matrix<double, StateSize, StateSize> P =
        Eigen::Matrix<double, StateSize, StateSize>::Identity();
    Eigen::Matrix<double, StateSize, StateSize> Q =
        Eigen::Matrix<double, StateSize, StateSize>::Identity() * 0.01;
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

    using TransitionFunction = std::function<StateVector(const StateVector &, double)>;
    using MeasurementFunction = std::function<MeasurementVector(const StateVector &)>;
    using TransitionJacobianFunction = std::function<StateMatrix(const StateVector &, double)>;
    using MeasurementJacobianFunction = std::function<MeasurementJacobian(const StateVector &)>;

    SimpleEKF(TransitionFunction transition_function,
              MeasurementFunction measurement_function,
              TransitionJacobianFunction transition_jacobian = nullptr,
              MeasurementJacobianFunction measurement_jacobian = nullptr)
        : transition_function_(std::move(transition_function)),
          measurement_function_(std::move(measurement_function)),
          transition_jacobian_(std::move(transition_jacobian)),
          measurement_jacobian_(std::move(measurement_jacobian)) {}

    void init(const StateVector &initial_state, const EKFConfig<StateSize, MeasurementSize> &config) {
        x_ = initial_state;
        P_ = config.P;
        Q_ = config.Q;
        R_ = config.R;
        initialized_ = true;
    }

    bool isInitialized() const { return initialized_; }

    void predict(double dt) {
        if (!initialized_) throw std::runtime_error("SimpleEKF not initialized");
        StateMatrix F_k = computeTransitionJacobian(x_, dt);
        x_ = transition_function_(x_, dt);
        P_ = F_k * P_ * F_k.transpose() + Q_ * dt;
    }

    double update(const MeasurementVector &z) {
        if (!initialized_) throw std::runtime_error("SimpleEKF not initialized");
        MeasurementVector predicted_measurement = measurement_function_(x_);
        MeasurementVector y = z - predicted_measurement;
        MeasurementJacobian H_k = computeMeasurementJacobian(x_);

        MeasurementMatrix S = H_k * P_ * H_k.transpose() + R_;
        KalmanGain K = P_ * H_k.transpose() * S.inverse();

        x_ = x_ + K * y;
        StateMatrix I = StateMatrix::Identity();
        // Joseph 形式更新协方差以增强数值稳定性
        StateMatrix I_KH = I - K * H_k;
        P_ = I_KH * P_ * I_KH.transpose() + K * R_ * K.transpose();

        last_nis_ = y.transpose() * S.inverse() * y;
        return last_nis_;
    }

    void setMeasurementFunction(MeasurementFunction measurement_function) {
        measurement_function_ = std::move(measurement_function);
    }

    void setProcessNoise(const StateMatrix &Q) { Q_ = Q; }
    void setMeasurementNoise(const MeasurementMatrix &R) { R_ = R; }
    void setState(const StateVector &x) { x_ = x; }
    void setCovariance(const StateMatrix &P) { P_ = P; }

    const StateVector &getState() const { return x_; }
    const StateMatrix &getCovariance() const { return P_; }
    double getLastNIS() const { return last_nis_; }

private:
    StateMatrix computeTransitionJacobian(const StateVector &x, double dt) const {
        if (transition_jacobian_) return transition_jacobian_(x, dt);
        StateMatrix F = StateMatrix::Zero();
        constexpr double eps = 1e-6;
        for (int i = 0; i < StateSize; ++i) {
            StateVector xp = x;
            StateVector xm = x;
            xp(i) += eps;
            xm(i) -= eps;
            F.col(i) = (transition_function_(xp, dt) - transition_function_(xm, dt)) / (2.0 * eps);
        }
        return F;
    }

    MeasurementJacobian computeMeasurementJacobian(const StateVector &x) const {
        if (measurement_jacobian_) return measurement_jacobian_(x);
        MeasurementJacobian H = MeasurementJacobian::Zero();
        constexpr double eps = 1e-6;
        for (int i = 0; i < StateSize; ++i) {
            StateVector xp = x;
            StateVector xm = x;
            xp(i) += eps;
            xm(i) -= eps;
            H.col(i) = (measurement_function_(xp) - measurement_function_(xm)) / (2.0 * eps);
        }
        return H;
    }

    TransitionFunction transition_function_;
    MeasurementFunction measurement_function_;
    TransitionJacobianFunction transition_jacobian_;
    MeasurementJacobianFunction measurement_jacobian_;

    StateVector x_ = StateVector::Zero();
    StateMatrix P_ = StateMatrix::Identity();
    StateMatrix Q_ = StateMatrix::Identity() * 0.01;
    MeasurementMatrix R_ = MeasurementMatrix::Identity() * 0.1;
    double last_nis_ = 0.0;
    bool initialized_ = false;
};

}  // namespace rm_capstone
