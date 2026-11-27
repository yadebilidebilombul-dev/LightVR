#pragma once

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#define WIN32_LEAN_AND_MEAN
#define _WINSOCK_DEPRECATED_NO_WARNINGS
#include <winsock2.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include <atomic>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace lightvr {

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

struct StereoFrame {
    std::vector<uint8_t> stereo; // Single stereo frame
};

struct Snapshot {
    double ts = 0.0;
    SensorSample imu;
    StereoFrame frames;
    FrameSettings settings;
    std::string phone_ip;
};

class LightVRBridge {
public:
    LightVRBridge();
    ~LightVRBridge();

    void Start();
    void Stop();
    bool IsRunning() const;

    Snapshot GetSnapshot() const;
    void SetPhoneAddress(const std::string &ip);
    // Accept stereo frame by value so callers can move into the bridge without extra copies
    void SetStereoFrame(std::vector<uint8_t> stereo);
    void SetStereoFrameWithCodec(std::vector<uint8_t> stereo, uint8_t codec_type);
    bool SendFrameToPhone(const std::vector<uint8_t> &stereo, uint8_t codec_type = 0);
    // Process a JSON payload from an in-process client (direct communication)
    void ProcessClientResponse(const std::string &payload);
    
    // Codec negotiation
    void SetSelectedCodec(uint8_t codec_type) { 
        g_selected_codec_.store(codec_type);
        // Notify driver via callback if set
        if (codec_change_callback_) {
            codec_change_callback_(codec_type);
        }
    }
    uint8_t GetSelectedCodec() const { return g_selected_codec_.load(); }
    
    // Set callback for codec changes
    using CodecChangeCallback = std::function<void(uint8_t)>;
    void SetCodecChangeCallback(CodecChangeCallback callback) {
        codec_change_callback_ = std::move(callback);
        if (codec_change_callback_) {
            codec_change_callback_(g_selected_codec_.load());
        }
    }
    
    // Static codec selection
    static std::atomic<uint8_t> g_selected_codec_; // 0 = JPEG, 1 = H.264
    
private:
    void RunUdpSensorListener();
    void RunUdpVideoListener();
    void SendLatestFrameToPhone();
    void HandleSensors(const std::string &payload);
    void HandleVideoSettings(const std::string &payload);

    std::atomic<bool> running_{false};
    std::atomic<bool> is_shutting_down_{false};
    mutable std::mutex imu_mutex_;
    mutable std::mutex frame_mutex_;
    mutable std::mutex phone_mutex_;

    SensorSample latest_sensor_;
    StereoFrame latest_frames_;
    FrameSettings latest_settings_;
    std::string phone_ip_;

    std::thread sensor_thread_;
    std::thread video_thread_;
    
#ifdef _WIN32
    SOCKET video_send_socket_;
#else
    int video_send_socket_;
#endif
    std::mutex video_send_socket_mutex_;
    
    // Codec change callback
    CodecChangeCallback codec_change_callback_;
};

} // namespace lightvr
