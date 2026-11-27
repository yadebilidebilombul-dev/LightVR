#include "pose_tracker.h"

#include <cmath>

namespace lightvr {

namespace {
constexpr double kPi = 3.14159265358979323846;

Quat AngleAxis(double angleRad, double ax, double ay, double az) {
    const double half = angleRad * 0.5;
    const double s = std::sin(half);
    return {std::cos(half), ax * s, ay * s, az * s};
}
} // namespace

Quat PoseTracker::Multiply(const Quat& a, const Quat& b) {
    return {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w
    };
}

Quat PoseTracker::Normalize(const Quat& q) {
    const double n2 = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if (n2 < 1e-12) return {1.0, 0.0, 0.0, 0.0};
    const double inv = 1.0 / std::sqrt(n2);
    return {q.w * inv, q.x * inv, q.y * inv, q.z * inv};
}

Quat PoseTracker::AndroidToSteamVr(double qw, double qx, double qy, double qz) {
    const Quat qWorld = AngleAxis(-kPi * 0.5, 1.0, 0.0, 0.0);
    const Quat qDevice = AngleAxis(-kPi * 0.5, 0.0, 0.0, 1.0);
    const Quat qRaw = Normalize({qw, qx, qy, qz});
    return Normalize(Multiply(Multiply(qWorld, qRaw), qDevice));
}

void PoseTracker::UpdateImu(const protocol::ImuPosePayload& imu) {
    const double norm2 = static_cast<double>(imu.qw) * imu.qw +
                         static_cast<double>(imu.qx) * imu.qx +
                         static_cast<double>(imu.qy) * imu.qy +
                         static_cast<double>(imu.qz) * imu.qz;
    if (!std::isfinite(norm2) || norm2 < 1e-8) return;

    const Quat world = AndroidToSteamVr(imu.qw, imu.qx, imu.qy, imu.qz);

    std::lock_guard<std::mutex> lock(mutex_);
    latestRaw_ = {imu.qw, imu.qx, imu.qy, imu.qz};
    latestWorld_ = world;
    // Map Android landscape-left phone gyro (X=right-edge/pitch? Wait: landscape left maps device Y->right, -X->up, Z->out of screen):
    // Note: Keep angular velocity small/accurate in HMD head space (+X right, +Y up, +Z back -> in landscape-left: X_head=-Y_phone, Y_head=X_phone, Z_head=Z_phone)
    angularVel_ = {
        static_cast<double>(-imu.gy),
        static_cast<double>(imu.gx),
        static_cast<double>(imu.gz)
    };
    hasImu_ = true;
}

void PoseTracker::Recenter() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!hasImu_) return;

    // Extract forward vector (0, 0, -1) rotated by latestWorld_ on the horizontal XZ plane.
    const Quat& q = latestWorld_;
    const double fx = -2.0 * (q.w * q.y + q.x * q.z);
    const double fz = -1.0 + 2.0 * (q.x * q.x + q.y * q.y);
    const double yaw = std::atan2(-fx, -fz);
    recenterYaw_ = AngleAxis(-yaw, 0.0, 1.0, 0.0);
}

void PoseTracker::SetStandingHeight(double meters) {
    std::lock_guard<std::mutex> lock(mutex_);
    basePosition_[1] = meters;
}

PoseSnapshot PoseTracker::GetPose() const {
    std::lock_guard<std::mutex> lock(mutex_);
    PoseSnapshot snap;
    snap.orientation = hasImu_
        ? Normalize(Multiply(recenterYaw_, latestWorld_))
        : Quat{1.0, 0.0, 0.0, 0.0};
    snap.position = basePosition_;
    snap.angularVelocity = angularVel_;
    snap.hasImuData = hasImu_;
    return snap;
}

} // namespace lightvr
