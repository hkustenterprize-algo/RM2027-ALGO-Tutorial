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
        P_ = (StateMatrix::Identity() - K * H_k) * P_;

        last_nis_ = y.transpose() * S.inverse() * y;
        return last_nis_;
    }

    void setMeasurementFunction(MeasurementFunction measurement_function) {
        measurement_function_ = std::move(measurement_function);
    }
    void setMeasurementJacobianFunction(MeasurementJacobianFunction measurement_jacobian) {
        measurement_jacobian_ = std::move(measurement_jacobian);
    }
    void setProcessNoise(const StateMatrix &Q) { Q_ = Q; }
    void setMeasurementNoise(const MeasurementMatrix &R) { R_ = R; }

    const StateVector &getState() const { return x_; }
    void setState(const StateVector &x) { x_ = x; }
    double getLastNIS() const { return last_nis_; }

private:
    StateMatrix computeTransitionJacobian(const StateVector &x, double dt) const {
        if (transition_jacobian_) return transition_jacobian_(x, dt);
        const double epsilon = 1e-6;
        StateMatrix F = StateMatrix::Zero();
        for (int column = 0; column < StateSize; ++column) {
            StateVector x_plus = x;
            StateVector x_minus = x;
            x_plus(column) += epsilon;
            x_minus(column) -= epsilon;
            F.col(column) = (transition_function_(x_plus, dt) - transition_function_(x_minus, dt)) / (2.0 * epsilon);
        }
        return F;
    }

    MeasurementJacobian computeMeasurementJacobian(const StateVector &x) const {
        if (measurement_jacobian_) return measurement_jacobian_(x);
        const double epsilon = 1e-6;
        MeasurementJacobian H = MeasurementJacobian::Zero();
        for (int column = 0; column < StateSize; ++column) {
            StateVector x_plus = x;
            StateVector x_minus = x;
            x_plus(column) += epsilon;
            x_minus(column) -= epsilon;
            H.col(column) = (measurement_function_(x_plus) - measurement_function_(x_minus)) / (2.0 * epsilon);
        }
        return H;
    }

    StateVector x_ = StateVector::Zero();
    StateMatrix P_ = StateMatrix::Identity();
    StateMatrix Q_ = StateMatrix::Identity() * 0.01;
    MeasurementMatrix R_ = MeasurementMatrix::Identity() * 0.1;
    TransitionFunction transition_function_;
    MeasurementFunction measurement_function_;
    TransitionJacobianFunction transition_jacobian_;
    MeasurementJacobianFunction measurement_jacobian_;
    bool initialized_ = false;
    double last_nis_ = 0.0;
};

}  // namespace rm_tuto
