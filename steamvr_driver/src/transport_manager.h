#pragma once

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#define WIN32_LEAN_AND_MEAN
#define _WINSOCK_DEPRECATED_NO_WARNINGS
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include "transport_channel.h"
#include "udp_transport_channel.h"
#include "usb_transport_channel.h"

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

namespace lightvr {

class TransportManager {
public:
    enum class TransportType { UDP, USB, AUTO };

    TransportManager();
    ~TransportManager();

    void SetTransportType(TransportType type);
    void SetTargetAddress(const std::string& address);
    void SendFrame(const std::vector<uint8_t>& data, uint8_t codec);
    void SendSettings(const FrameSettings& settings);
    void SetSensorCallback(std::function<void(const SensorSample&)> callback);
    void SetSettingsCallback(std::function<void(const FrameSettings&)> callback);
    void SetCodecCallback(std::function<void(uint8_t)> callback);
    uint8_t GetSelectedCodec() const;
    void Start();
    void Stop();
    bool IsRunning() const;
    TransportType GetTransportType() const { return current_type_; }
    const char* GetActiveTransportName() const;

private:
    void CreateChannel();
    void ProcessDataCallback(const std::string& data);
    void ParseSensorData(const std::string& json, SensorSample& sample);
    void ParseSettingsData(const std::string& json, FrameSettings& settings);

    std::unique_ptr<ITransportChannel> channel_;
    std::unique_ptr<ITransportChannel> usb_channel_;
    TransportType current_type_ = TransportType::UDP;
    TransportType requested_type_ = TransportType::UDP;
    std::string target_address_;
    std::function<void(const SensorSample&)> sensor_callback_;
    std::function<void(const FrameSettings&)> settings_callback_;
    std::function<void(uint8_t)> codec_callback_;
    std::atomic<bool> running_{false};
    mutable std::mutex channel_mutex_;
};

} // namespace lightvr
