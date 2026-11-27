#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "video_generator.h"

namespace lightvr {

// Define SensorSample and FrameSettings here (will be the canonical location)
struct SensorSample {
    double t = 0.0;
    float acc[3] = {0.0f, 0.0f, 0.0f};
    float gyro[3] = {0.0f, 0.0f, 0.0f};
    float mag[3] = {0.0f, 0.0f, 0.0f};
    float rot[4] = {0.0f, 0.0f, 0.0f, 1.0f};
    float pose[3] = {0.0f, 0.0f, 0.0f};
    double pose_t = 0.0;
    bool pose_valid = false;
};

struct FrameSettings {
    float ls = 1.0f;
    float rs = 1.0f;
    int ipd = 0;
};

// Legacy Settings structure - will be replaced by FrameSettings
struct Settings {
    float ls = 1.0f;
    float rs = 1.0f;
    int ipd = 0;
    bool center = false;
    float mount_yaw = 0.0f;
    float mount_pitch = 0.0f;
    float mount_roll = 0.0f;
};

// Legacy FrameData structure - will be removed
struct FrameData {
    std::vector<uint8_t> stereo; // Single stereo frame
};

// Legacy Snapshot structure - will be updated
struct Snapshot {
    double ts = 0.0;
    SensorSample imu;
    FrameData frames;
    Settings settings;
};

class LightVRBridgeClient {
public:
    LightVRBridgeClient();
    ~LightVRBridgeClient();

    bool Refresh();
    Snapshot GetSnapshot() const;
    void SetPhoneAddress(const std::string &ip);
    bool SendSnapshotToPhone();
    void SetFrame(const std::vector<uint8_t>& stereo);
    bool GetCenteringRequested() const;
    void ClearCenteringRequested();
    void SetSelectedCodec(uint8_t codec_type); // 0 = JPEG, 1 = H.264

private:
    Snapshot snapshot_;
    std::string phone_ip_;
    mutable std::mutex snapshot_mutex_;
    std::atomic<bool> initialized_{false};
    std::unique_ptr<VideoGenerator> video_gen_;
};

} // namespace lightvr
