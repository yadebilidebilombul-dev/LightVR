#pragma once

#include <functional>
#include <string>
#include <vector>

namespace lightvr {

// Sensor data structure (IMU data from phone)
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

// Frame settings structure (from phone)
struct FrameSettings {
    float ls = 1.0f;
    float rs = 1.0f;
    int ipd = 0;
};

// Abstract interface for transport channels (UDP, USB, etc.)
class ITransportChannel {
public:
    virtual ~ITransportChannel() = default;

    // Connect to target (IP:port for UDP, device path for USB)
    virtual bool Connect(const std::string& target) = 0;

    // Disconnect from target
    virtual void Disconnect() = 0;

    // Send frame data with codec type (0 = JPEG, 1 = H.264)
    virtual bool SendFrame(const std::vector<uint8_t>& data, uint8_t codec) = 0;

    // Send frame settings to client
    virtual bool SendSettings(const FrameSettings& settings) = 0;

    // Set callback for receiving data from client (JSON strings)
    virtual void SetDataCallback(std::function<void(const std::string&)> callback) = 0;

    // Check if channel is connected
    virtual bool IsConnected() const = 0;

    // Get channel type name for logging
    virtual const char* GetChannelName() const = 0;
};

} // namespace lightvr