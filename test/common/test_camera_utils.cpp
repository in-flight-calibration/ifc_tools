#include <ifc_tools/common/camera_utils.hpp>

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
    using ifc_tools::CameraUtils;

    bool ok = true;
    ok &= check(std::abs(CameraUtils::fovToFocalLength(M_PI / 2.0) - 1.0) < 1e-12, "90 deg FOV is focal length 1");
    ok &= check(std::abs(CameraUtils::focalLengthToFov(1.0) - M_PI / 2.0) < 1e-12, "focal length 1 is 90 deg FOV");
    ok &= check(std::abs(CameraUtils::focalLengthToFov(CameraUtils::fovToFocalLength(1.1)) - 1.1) < 1e-12, "round trip");

    std::printf("%s\n", ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
