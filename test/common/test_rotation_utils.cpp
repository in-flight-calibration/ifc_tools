#include <ifc_tools/common/rotation_utils.hpp>

#include <Eigen/Geometry>

#include <cmath>
#include <cstdio>

namespace
{

bool check(bool condition, const char* name)
{
    std::printf("%s: %s\n", condition ? "PASS" : "FAIL", name);
    return condition;
}

}

int main()
{
    using ifc_tools::RotationUtils;

    bool ok = true;
    const Eigen::Vector3d rotation_vector(0.3, -0.5, 1.1);
    const Eigen::Quaterniond rotation = RotationUtils::exp(rotation_vector);
    const Eigen::Quaterniond expected(Eigen::AngleAxisd(rotation_vector.norm(), rotation_vector.normalized()));
    ok &= check(rotation.angularDistance(expected) < 1e-12, "exp matches Eigen::AngleAxis");
    ok &= check((RotationUtils::log(rotation) - rotation_vector).norm() < 1e-12, "log inverts exp");
    ok &= check((RotationUtils::log(Eigen::Quaterniond(-rotation.coeffs())) - rotation_vector).norm() < 1e-12, "log is the same for -q");
    ok &= check(RotationUtils::exp(Eigen::Vector3d::Zero().eval()).isApprox(Eigen::Quaterniond::Identity()), "exp of zero is identity");
    ok &= check(RotationUtils::log(Eigen::Quaterniond::Identity()).norm() == 0.0, "log of identity is zero");

    const Eigen::Vector3d roll_pitch_yaw(0.2, -0.4, 2.5);
    const Eigen::Quaterniond from_rpy = RotationUtils::fromRollPitchYaw(roll_pitch_yaw);
    ok &= check((RotationUtils::toRollPitchYaw(from_rpy) - roll_pitch_yaw).norm() < 1e-12, "roll/pitch/yaw round trip");
    const Eigen::Vector3d forward(std::cos(2.5) * std::cos(-0.4), std::sin(2.5) * std::cos(-0.4), -std::sin(-0.4));
    ok &= check((from_rpy * Eigen::Vector3d::UnitX() - forward).norm() < 1e-12, "ZYX order: yaw and pitch rotate the x axis");

    std::printf("%s\n", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
