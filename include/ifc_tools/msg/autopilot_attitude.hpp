#pragma once

#include <ifc_tools/processing/interpolator.hpp>
#include <ifc_tools/receiver/buffered_receiver.hpp>

#include <ifc_msgs/msg/autopilot_attitude.hpp>
#include <rclcpp/time.hpp>

#include <Eigen/Geometry>

#include <cmath>
#include <cstdint>
#include <optional>

namespace ifc_tools
{

struct AutopilotAttitude
{
    int64_t timestamp = 0;
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
    Eigen::Vector3d angular_velocity = Eigen::Vector3d::Zero();
};

using AutopilotAttitudeReceiver = BufferedReceiver<ifc_msgs::msg::AutopilotAttitude, AutopilotAttitude>;

class AutopilotAttitudeUtils
    : public MessageConverter<ifc_msgs::msg::AutopilotAttitude, AutopilotAttitude>,
      public InterpolationMethod<AutopilotAttitude>
{
public:
    std::optional<AutopilotAttitude> convert(const ifc_msgs::msg::AutopilotAttitude& message) const override
    {
        const Eigen::Quaterniond q(message.q[3], message.q[0], message.q[1], message.q[2]);
        const double norm = q.norm();

        if (!std::isfinite(norm) || norm <= 0.0)
        {
            return std::nullopt;
        }

        return AutopilotAttitude{
            rclcpp::Time(message.header.stamp).nanoseconds(),
            q.normalized(),
            Eigen::Vector3f(message.angular_velocity[0], message.angular_velocity[1], message.angular_velocity[2]).cast<double>()};
    }

    AutopilotAttitude interpolate(const AutopilotAttitude& a, const AutopilotAttitude& b, float alpha) const override
    {
        Eigen::Quaterniond delta = a.q.conjugate() * b.q;

        if (delta.w() < 0.0)
        {
            delta.coeffs() = -delta.coeffs();
        }

        const Eigen::AngleAxisd rotation(delta);
        return {
            a.timestamp,
            (a.q * Eigen::Quaterniond(Eigen::AngleAxisd(alpha * rotation.angle(), rotation.axis()))).normalized(),
            a.angular_velocity + static_cast<double>(alpha) * (b.angular_velocity - a.angular_velocity)};
    }
};

}
