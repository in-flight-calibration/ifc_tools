#pragma once

#include <ifc_tools/common/rotation_utils.hpp>
#include <ifc_tools/processing/interpolator.hpp>
#include <ifc_tools/receiver/buffered_receiver.hpp>

#include <ifc_msgs/msg/autopilot_global_position.hpp>
#include <rclcpp/time.hpp>

#include <Eigen/Dense>

#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <utility>

namespace ifc_tools
{

struct AutopilotGlobalPosition
{
    int64_t timestamp = 0;
    double latitude = std::numeric_limits<double>::quiet_NaN();
    double longitude = std::numeric_limits<double>::quiet_NaN();
    float altitude_amsl = std::numeric_limits<float>::quiet_NaN();
};

using AutopilotGlobalPositionReceiver = BufferedReceiver<ifc_msgs::msg::AutopilotGlobalPosition, AutopilotGlobalPosition>;

class AutopilotGlobalPositionUtils
    : public MessageConverter<ifc_msgs::msg::AutopilotGlobalPosition, AutopilotGlobalPosition>,
      public InterpolationMethod<AutopilotGlobalPosition>
{
public:
    std::optional<AutopilotGlobalPosition> convert(const ifc_msgs::msg::AutopilotGlobalPosition& message) const override
    {
        return AutopilotGlobalPosition{
            rclcpp::Time(message.header.stamp).nanoseconds(),
            message.latitude,
            message.longitude,
            message.altitude};
    }

    AutopilotGlobalPosition interpolate(const AutopilotGlobalPosition& a, const AutopilotGlobalPosition& b, float alpha) const override
    {
        const double t = static_cast<double>(alpha);
        const auto to_vector = [](double latitude, double longitude)
        {
            const double lat = RotationUtils::radians(latitude);
            const double lon = RotationUtils::radians(longitude);
            return Eigen::Vector3d(std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon), std::sin(lat));
        };

        const auto to_lat_lon = [](const Eigen::Vector3d& n)
        {
            return std::pair<double, double> {RotationUtils::degrees(std::atan2(n.z(), std::hypot(n.x(), n.y()))), RotationUtils::degrees(std::atan2(n.y(), n.x()))};
        };

        const Eigen::Vector3d n = ((1.0 - t) * to_vector(a.latitude, a.longitude) + t * to_vector(b.latitude, b.longitude)).normalized();
        const auto [latitude, longitude] = to_lat_lon(n);
        return {
            a.timestamp,
            latitude,
            longitude,
            a.altitude_amsl + alpha * (b.altitude_amsl - a.altitude_amsl)};
    }
};

}
