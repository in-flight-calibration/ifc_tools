#pragma once

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ifc_tools
{

struct RotationUtils
{
    template <typename T>
    static T radians(const T& angle)
    {
        return angle * (std::numbers::pi / 180.0);
    }

    template <typename T>
    static T degrees(const T& angle)
    {
        return angle * (180.0 / std::numbers::pi);
    }

    template <typename T>
    static Eigen::Quaternion<T> exp(const Eigen::Matrix<T, 3, 1>& rotation_vector)
    {
        using std::cos;
        using std::sin;
        using std::sqrt;

        const T angle_squared = rotation_vector.squaredNorm();

        if (angle_squared > T(0.0))
        {
            const T angle = sqrt(angle_squared);
            const T k = sin(angle / T(2.0)) / angle;
            return {cos(angle / T(2.0)), k * rotation_vector.x(), k * rotation_vector.y(), k * rotation_vector.z()};
        }

        return {T(1.0), T(0.5) * rotation_vector.x(), T(0.5) * rotation_vector.y(), T(0.5) * rotation_vector.z()};
    }

    template <typename T>
    static Eigen::Matrix<T, 3, 1> log(const Eigen::Quaternion<T>& rotation)
    {
        using std::atan2;
        using std::sqrt;

        const Eigen::Matrix<T, 3, 1> axis = rotation.vec();
        const T sin_squared = axis.squaredNorm();

        if (sin_squared > T(0.0))
        {
            const T sin_half = sqrt(sin_squared);
            const T cos_half = rotation.w();
            const T angle = cos_half < T(0.0) ? T(2.0) * atan2(-sin_half, -cos_half) : T(2.0) * atan2(sin_half, cos_half);
            return axis * (angle / sin_half);
        }

        return axis * T(2.0);
    }

    static Eigen::Quaterniond fromRollPitchYaw(const Eigen::Vector3d& roll_pitch_yaw)
    {
        return Eigen::Quaterniond(
            Eigen::AngleAxisd(roll_pitch_yaw.z(), Eigen::Vector3d::UnitZ())
            * Eigen::AngleAxisd(roll_pitch_yaw.y(), Eigen::Vector3d::UnitY())
            * Eigen::AngleAxisd(roll_pitch_yaw.x(), Eigen::Vector3d::UnitX()));
    }

    static Eigen::Vector3d toRollPitchYaw(const Eigen::Quaterniond& rotation)
    {
        const Eigen::Matrix3d r = rotation.toRotationMatrix();
        return {std::atan2(r(2, 1), r(2, 2)), -std::asin(std::clamp(r(2, 0), -1.0, 1.0)), std::atan2(r(1, 0), r(0, 0))};
    }
};

}
