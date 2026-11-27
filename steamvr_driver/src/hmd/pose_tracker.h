#pragma once

#include "protocol/wire_protocol.h"

#include <array>
#include <atomic>
#include <mutex>

namespace lightvr {

struct Quat {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct PoseSnapshot {
    Quat orientation{};
    std::array<double, 3> position{0.0, 1.6, 0.0};
    std::array<double, 3> angularVelocity{0.0, 0.0, 0.0};
    bool hasImuData = false;
};

// Thread-safe 3DoF + standing baseline pose tracker with yaw recenter support.
class PoseTracker {
public:
    PoseTracker() = default;

    void UpdateImu(const protocol::ImuPosePayload& imu);
    void Recenter();
    void SetStandingHeight(double meters);

    PoseSnapshot GetPose() const;

    // Converts raw Android TYPE_ROTATION_VECTOR quaternion into SteamVR landscape-left HMD orientation.
    static Quat AndroidToSteamVr(double qw, double qx, double qy, double qz);
    static Quat Multiply(const Quat& a, const Quat& b);
    static Quat Normalize(const Quat& q);

private:
    mutable std::mutex mutex_;
    Quat latestRaw_{1.0, 0.0, 0.0, 0.0};
    Quat latestWorld_{1.0, 0.0, 0.0, 0.0};
    Quat recenterYaw_{1.0, 0.0, 0.0, 0.0};
    std::array<double, 3> angularVel_{0.0, 0.0, 0.0};
    std::array<double, 3> basePosition_{0.0, 1.6, 0.0};
    bool hasImu_ = false;
};

} // namespace lightvr
