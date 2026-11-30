#pragma once

#include <cmath>

namespace ifc_tools
{

struct CameraUtils
{
    static double focalLengthToFov(double focal_length)
    {
        return 2.0 * std::atan(1.0 / focal_length);
    }

    static double fovToFocalLength(double fov)
    {
        return 1.0 / std::tan(fov / 2.0);
    }
};

}
