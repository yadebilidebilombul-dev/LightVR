#include "hmd/pose_tracker.h"

#include <cmath>
#include <cstdio>

using namespace lightvr;

namespace {

int g_failures = 0;

void Check(bool cond, const char* msg, int line) {
    if (!cond) {
        std::fprintf(stderr, "FAIL line %d: %s\n", line, msg);
        ++g_failures;
    }
}

#define EXPECT_TRUE(x) Check((x), #x, __LINE__)

void RotateVector(const Quat& q, double vx, double vy, double vz, double& ox, double& oy, double& oz) {
    const double qx = q.x, qy = q.y, qz = q.z, qw = q.w;
    const double tx = 2.0 * (qy * vz - qz * vy);
    const double ty = 2.0 * (qz * vx - qx * vz);
    const double tz = 2.0 * (qx * vy - qy * vx);
    ox = vx + qw * tx + (qy * tz - qz * ty);
    oy = vy + qw * ty + (qz * tx - qx * tz);
    oz = vz + qw * tz + (qx * ty - qy * tx);
}

void TestRecenterAlignsForwardToNegativeZ() {
    PoseTracker tracker;

    // Construct an upright Landscape-Left Android pose rotated by arbitrary yaw around world +Z (Up).
    const double pi = 3.14159265358979323846;
    auto aa = [](double ang, double x, double y, double z) -> Quat {
        const double h = ang * 0.5;
        const double s = std::sin(h);
        return {std::cos(h), x * s, y * s, z * s};
    };
    const Quat qWorldInv = aa(pi * 0.5, 1.0, 0.0, 0.0);
    const Quat qDeviceInv = aa(pi * 0.5, 0.0, 0.0, 1.0);
    const Quat qYawWorld = aa(1.23, 0.0, 0.0, 1.0); // Rotate ~70 deg yaw around Android Up (+Z)
    const Quat qPitchTilt = aa(0.15, 1.0, 0.0, 0.0); // Slight 8.6 deg pitch tilt
    const Quat qRaw = PoseTracker::Normalize(
        PoseTracker::Multiply(qYawWorld, PoseTracker::Multiply(PoseTracker::Multiply(qWorldInv, qPitchTilt), qDeviceInv)));

    protocol::ImuPosePayload imu{};
    imu.qw = static_cast<float>(qRaw.w);
    imu.qx = static_cast<float>(qRaw.x);
    imu.qy = static_cast<float>(qRaw.y);
    imu.qz = static_cast<float>(qRaw.z);
    imu.gx = 0.1f;
    imu.gy = 0.2f;
    imu.gz = 0.3f;
    tracker.UpdateImu(imu);

    auto before = tracker.GetPose();
    EXPECT_TRUE(before.hasImuData);

    tracker.Recenter();
    auto after = tracker.GetPose();
    double fx = 0, fy = 0, fz = 0;
    RotateVector(after.orientation, 0.0, 0.0, -1.0, fx, fy, fz);

    // After recentering yaw, horizontal forward X must be ~0 and forward Z must point towards -Z (< -0.9).
    EXPECT_TRUE(std::fabs(fx) < 1e-4);
    EXPECT_TRUE(fz < -0.9);
}

void TestInvalidImuIgnored() {
    PoseTracker tracker;
    protocol::ImuPosePayload bad{};
    bad.qw = 0.0f; bad.qx = 0.0f; bad.qy = 0.0f; bad.qz = 0.0f;
    tracker.UpdateImu(bad);
    EXPECT_TRUE(!tracker.GetPose().hasImuData);
}

} // namespace

int main() {
    TestRecenterAlignsForwardToNegativeZ();
    TestInvalidImuIgnored();
    if (g_failures > 0) {
        std::fprintf(stderr, "TOTAL FAILURES: %d\n", g_failures);
        return 1;
    }
    std::printf("All LightVR pose tracker tests passed!\n");
    return 0;
}
