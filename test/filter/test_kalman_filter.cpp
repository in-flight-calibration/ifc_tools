#include <ifc_tools/filter/kalman_filter.hpp>

#include <cmath>
#include <cstdio>
#include <limits>

namespace
{

bool check(bool condition, const char* name)
{
    std::printf("%s: %s\n", condition ? "PASS" : "FAIL", name);
    return condition;
}

class RandomWalk final : public ifc_tools::KalmanFilter<1>
{
public:
    RandomWalk(double noise_per_s, const ifc_tools::KalmanFilterParameters& params)
        : KalmanFilter(params),
          _noise_per_s(noise_per_s)
    {
    }

    Correction correct(double z, double R)
    {
        return KalmanFilter::correct<1>(Measurement<1>::Constant(z), Observation<1>::Ones(), MeasurementCovariance<1>::Constant(R));
    }

protected:
    Covariance transition(double) const override
    {
        return Covariance::Identity();
    }

    Covariance process_noise(double dt) const override
    {
        return Covariance::Constant(_noise_per_s * dt);
    }

private:
    double _noise_per_s;
};

class ConstantVelocity final : public ifc_tools::KalmanFilter<2>
{
public:
    explicit ConstantVelocity(const ifc_tools::KalmanFilterParameters& params)
        : KalmanFilter(params)
    {
    }

protected:
    Covariance transition(double dt) const override
    {
        Covariance F = Covariance::Identity();
        F(0, 1) = dt;
        return F;
    }

    Covariance process_noise(double) const override
    {
        return Covariance::Zero();
    }
};

}

int main()
{
    bool ok = true;
    const ifc_tools::KalmanFilterParameters ungated;
    const ifc_tools::KalmanFilterParameters gate{.innovation_gate = 3.0};

    RandomWalk walk(2.0, ungated);
    walk.initialize(RandomWalk::State::Constant(10.0), RandomWalk::Covariance::Constant(4.0));
    walk.predict(0.5);
    ok &= check(walk.state()(0) == 10.0 && walk.covariance()(0, 0) == 5.0, "predict keeps the state and adds the process noise");

    walk.predict(-1.0);
    walk.predict(0.0);
    ok &= check(walk.covariance()(0, 0) == 5.0, "a non-positive step does not predict");

    ok &= check(walk.correct(14.0, 5.0) == RandomWalk::Correction::ACCEPTED, "correct accepts a measurement");
    ok &= check(walk.state()(0) == 12.0 && walk.covariance()(0, 0) == 2.5, "equal variances halve the gap and the covariance");

    ok &= check(walk.correct(std::numeric_limits<double>::quiet_NaN(), 1.0) == RandomWalk::Correction::INVALID, "a NaN measurement is invalid");
    ok &= check(walk.state()(0) == 12.0 && walk.covariance()(0, 0) == 2.5, "an invalid measurement leaves the state unchanged");

    RandomWalk gated(0.0, gate);
    gated.initialize(RandomWalk::State::Zero(), RandomWalk::Covariance::Constant(3.0));
    ok &= check(gated.correct(3.0 * 2.0 + 0.01, 1.0) == RandomWalk::Correction::REJECTED, "a measurement outside the innovation gate is rejected");
    ok &= check(gated.state()(0) == 0.0 && gated.covariance()(0, 0) == 3.0, "a rejected measurement leaves the state unchanged");
    ok &= check(gated.correct(3.0 * 2.0 - 0.01, 1.0) == RandomWalk::Correction::ACCEPTED, "a measurement inside the innovation gate is accepted");

    RandomWalk constant(0.0, ungated);
    constant.initialize(RandomWalk::State::Zero(), RandomWalk::Covariance::Constant(100.0));

    for (int i = 0; i < 100; ++i)
    {
        constant.correct(7.0 + ((i % 2) != 0 ? 1.0 : -1.0), 1.0);
    }

    ok &= check(std::abs(constant.state()(0) - 7.0) < 0.05 && constant.covariance()(0, 0) < 0.011, "converges on a constant value");

    ConstantVelocity motion(ungated);
    motion.initialize(ConstantVelocity::State::Zero(), ConstantVelocity::Covariance::Identity() * 1e6);
    const ConstantVelocity::Observation<1> position = (ConstantVelocity::Observation<1>() << 1.0, 0.0).finished();

    for (int i = 0; i < 50; ++i)
    {
        motion.predict(0.1);
        motion.correct<1>(ConstantVelocity::Measurement<1>::Constant(3.0 * 0.1 * (i + 1)), position, ConstantVelocity::MeasurementCovariance<1>::Constant(1e-4));
    }

    ok &= check(std::abs(motion.state()(1) - 3.0) < 0.01, "the transition matrix lets a position measurement estimate the velocity");

    return ok ? 0 : 1;
}
