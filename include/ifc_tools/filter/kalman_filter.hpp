#pragma once

#include <Eigen/Dense>

#include <limits>

namespace ifc_tools
{

struct KalmanFilterParameters
{
    double innovation_gate = std::numeric_limits<double>::infinity();
};

template<int StateSize>
class KalmanFilter
{
public:
    using State = Eigen::Matrix<double, StateSize, 1>;
    using Covariance = Eigen::Matrix<double, StateSize, StateSize>;

    template<int MeasurementSize>
    using Measurement = Eigen::Matrix<double, MeasurementSize, 1>;

    template<int MeasurementSize>
    using Observation = Eigen::Matrix<double, MeasurementSize, StateSize>;

    template<int MeasurementSize>
    using MeasurementCovariance = Eigen::Matrix<double, MeasurementSize, MeasurementSize>;

    enum class Correction
    {
        ACCEPTED,
        REJECTED,
        INVALID
    };

    explicit KalmanFilter(const KalmanFilterParameters& params)
        : _params(params)
    {
    }

    explicit KalmanFilter(KalmanFilterParameters&&) = delete;

    virtual ~KalmanFilter() = default;

    void initialize(const State& state, const Covariance& covariance)
    {
        _x = state;
        _P = covariance;
    }

    void predict(double dt)
    {
        if (!(dt > 0.0))
        {
            return;
        }

        const Covariance F = transition(dt);
        _x = F * _x;
        _P = F * _P * F.transpose() + process_noise(dt);
    }

    template<int MeasurementSize>
    Correction correct(
        const Measurement<MeasurementSize>& z,
        const Observation<MeasurementSize>& H,
        const MeasurementCovariance<MeasurementSize>& R)
    {
        const Measurement<MeasurementSize> innovation = z - H * _x;
        const MeasurementCovariance<MeasurementSize> S_inverse = (H * _P * H.transpose() + R).inverse();

        if ((innovation.transpose() * S_inverse * innovation)(0, 0) > _params.innovation_gate * _params.innovation_gate)
        {
            return Correction::REJECTED;
        }

        const Eigen::Matrix<double, StateSize, MeasurementSize> K = _P * H.transpose() * S_inverse;
        const State state = _x + K * innovation;
        const Covariance covariance = (Covariance::Identity() - K * H) * _P;

        if (state.hasNaN() || covariance.hasNaN())
        {
            return Correction::INVALID;
        }

        _x = state;
        _P = covariance;
        return Correction::ACCEPTED;
    }

    const State& state() const
    {
        return _x;
    }

    const Covariance& covariance() const
    {
        return _P;
    }

protected:
    State _x = State::Zero();
    Covariance _P = Covariance::Identity();

    virtual Covariance transition(double dt) const = 0;
    virtual Covariance process_noise(double dt) const = 0;

private:
    const KalmanFilterParameters& _params;
};

}
