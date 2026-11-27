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

#include "transport_channel.h"

#include <atomic>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace lightvr {

class UdpTransportChannel : public ITransportChannel {
public:
    UdpTransportChannel();
    ~UdpTransportChannel() override;

    // ITransportChannel interface
    bool Connect(const std::string& target) override;
    void Disconnect() override;
    bool SendFrame(const std::vector<uint8_t>& data, uint8_t codec) override;
    bool SendSettings(const FrameSettings& settings) override;
    void SetDataCallback(std::function<void(const std::string&)> callback) override;
    bool IsConnected() const override;
    const char* GetChannelName() const override { return "UDP"; }
    
    // Codec callback
    void SetCodecCallback(std::function<void(uint8_t)> callback);
    uint8_t GetSelectedCodec() const { return selected_codec_.load(); }

    // Static frame ID counter accessor
    static uint32_t GetNextFrameId() { return g_next_frame_id_.fetch_add(1) % 1000000; }

private:
    void RunSensorListener();
    void RunVideoListener();
    void SendDataFragments(SOCKET sock, const std::vector<uint8_t>& data, uint8_t eye_type, uint32_t fid, uint8_t codec_type);
    void SendBinaryFramePacket(SOCKET sock, const std::vector<uint8_t>& stereo, float ls, float rs, int ipd_val, uint8_t codec_type);
    void HandleSensors(const std::string& payload);
    void HandleVideoSettings(const std::string& payload);
    void HandleCodecNegotiation(const std::string& payload);

    static void NormalizeQuaternion(float* rot);

    std::atomic<bool> running_{false};
    std::atomic<bool> is_shutting_down_{false};
    mutable std::mutex sensor_mutex_;
    mutable std::mutex frame_mutex_;
    mutable std::mutex phone_mutex_;

    SensorSample latest_sensor_;
    FrameSettings latest_settings_;
    std::string phone_ip_;

    std::thread sensor_thread_;
    std::thread video_thread_;

#ifdef _WIN32
    SOCKET video_send_socket_;
    SOCKET sensor_socket_;
    SOCKET video_socket_;
#else
    int video_send_socket_;
    int sensor_socket_;
    int video_socket_;
#endif
    std::mutex video_send_socket_mutex_;

    std::function<void(const std::string&)> data_callback_;
    std::function<void(uint8_t)> codec_callback_;
    std::atomic<uint8_t> selected_codec_{0}; // Default JPEG

    static std::atomic<uint32_t> g_next_frame_id_;
};

} // namespace lightvr