#pragma once

#include <ifc_tools/processing/interpolator.hpp>
#include <ifc_tools/receiver/buffered_receiver.hpp>

#include <ifc_msgs/msg/autopilot_local_position.hpp>
#include <rclcpp/time.hpp>

#include <Eigen/Core>

#include <cstdint>
#include <limits>
#include <optional>

namespace ifc_tools
{

struct AutopilotLocalPosition
{
    int64_t timestamp = 0;
    Eigen::Vector3d position = Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
    Eigen::Vector3d velocity = Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
    double ref_lat = std::numeric_limits<double>::quiet_NaN();
    double ref_lon = std::numeric_limits<double>::quiet_NaN();
    float ref_alt = std::numeric_limits<float>::quiet_NaN();
};

using AutopilotLocalPositionReceiver = BufferedReceiver<ifc_msgs::msg::AutopilotLocalPosition, AutopilotLocalPosition>;

class AutopilotLocalPositionUtils
    : public MessageConverter<ifc_msgs::msg::AutopilotLocalPosition, AutopilotLocalPosition>,
      public InterpolationMethod<AutopilotLocalPosition>
{
public:
    std::optional<AutopilotLocalPosition> convert(const ifc_msgs::msg::AutopilotLocalPosition& message) const override
    {
        AutopilotLocalPosition result;
        result.timestamp = rclcpp::Time(message.header.stamp).nanoseconds();
        result.position = Eigen::Vector3f(message.position[0], message.position[1], message.position[2]).cast<double>();
        result.velocity = Eigen::Vector3f(message.velocity[0], message.velocity[1], message.velocity[2]).cast<double>();
        result.ref_lat = message.ref_lat;
        result.ref_lon = message.ref_lon;
        result.ref_alt = message.ref_alt;
        return result;
    }

    AutopilotLocalPosition interpolate(const AutopilotLocalPosition& a, const AutopilotLocalPosition& b, float alpha) const override
    {
        const double t = static_cast<double>(alpha);

        AutopilotLocalPosition result;
        result.timestamp = a.timestamp;
        result.position = a.position + t * (b.position - a.position);
        result.velocity = a.velocity + t * (b.velocity - a.velocity);

        if (a.ref_lat == b.ref_lat && a.ref_lon == b.ref_lon && a.ref_alt == b.ref_alt)
        {
            result.ref_lat = a.ref_lat;
            result.ref_lon = a.ref_lon;
            result.ref_alt = a.ref_alt;
        }

        return result;
    }
};

}
