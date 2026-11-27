#pragma once

#include "transport_channel.h"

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
#define SOCKET int
#define INVALID_SOCKET (-1)
#define closesocket close
#endif

#include <atomic>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace lightvr {

// USB transport channel using TCP over ADB reverse tunnels.
//
// Port layout (ADB reverse):
//   tcp:4048 — PC listens, phone connects. PC sends frames+settings, phone reads.
//   tcp:4049 — PC listens, phone connects. Phone sends sensor JSON, PC reads.
//
// TCP framing: every message is preceded by a 4-byte big-endian length.
//   [4 bytes: payload length][payload bytes]
//
class UsbTransportChannel : public ITransportChannel {
public:
    UsbTransportChannel();
    ~UsbTransportChannel() override;

    // ITransportChannel interface
    bool Connect(const std::string& target) override;
    void Disconnect() override;
    bool SendFrame(const std::vector<uint8_t>& data, uint8_t codec) override;
    bool SendSettings(const FrameSettings& settings) override;
    void SetDataCallback(std::function<void(const std::string&)> callback) override;
    bool IsConnected() const override;
    const char* GetChannelName() const override { return "USB"; }

    // Codec callback (for codec negotiation from phone)
    void SetCodecCallback(std::function<void(uint8_t)> callback);
    uint8_t GetSelectedCodec() const { return selected_codec_.load(); }

private:
    // Server threads: accept incoming phone connections
    void RunFrameServer();
    void RunSensorServer();

    // Sensor reader: reads JSON from phone on sensor connection
    void RunSensorReader();

    // Send a length-prefixed TCP message
    bool SendTcpMessage(SOCKET sock, const uint8_t* data, size_t len);

    // Read a length-prefixed TCP message (blocking)
    bool RecvTcpMessage(SOCKET sock, std::vector<uint8_t>& out_payload);

    // Build VRLI settings packet
    void BuildSettingsPacket(const FrameSettings& settings, std::vector<uint8_t>& out);

    // Build VRLI frame packet (single fragment, no splitting needed for TCP)
    void BuildFramePacket(const std::vector<uint8_t>& data, uint8_t codec,
                          uint32_t frame_id, std::vector<uint8_t>& out);

    // Send data fragments with UDP-style fragmentation (over TCP for reliability)
    void SendDataFragments(SOCKET sock, const std::vector<uint8_t>& data, uint8_t eye_type, uint32_t fid, uint8_t codec_type);

    void HandleSensorPayload(const std::string& json);
    void HandleVideoPayload(const std::string& json);

    static uint32_t NextFrameId();

    static const size_t FRAGMENT_SIZE = 1200; // Match UDP fragment size

    std::atomic<bool> running_{false};
    std::atomic<bool> is_shutting_down_{false};

    // Server sockets (listen for phone connections)
    SOCKET frame_server_socket_{INVALID_SOCKET};
    SOCKET sensor_server_socket_{INVALID_SOCKET};

    // Connected client sockets
    SOCKET frame_client_socket_{INVALID_SOCKET};
    SOCKET sensor_client_socket_{INVALID_SOCKET};

    mutable std::mutex frame_client_mutex_;
    mutable std::mutex sensor_client_mutex_;

    std::thread frame_server_thread_;
    std::thread sensor_server_thread_;
    std::thread sensor_reader_thread_;

    std::function<void(const std::string&)> data_callback_;
    std::function<void(uint8_t)> codec_callback_;
    std::atomic<uint8_t> selected_codec_{0};
    std::atomic<bool> settings_changed_{false};
    std::atomic<uint32_t> last_sent_settings_version_{0};

    FrameSettings latest_settings_;
    uint32_t current_settings_version_{0};
    mutable std::mutex settings_mutex_;

    static std::atomic<uint32_t> g_next_frame_id_;
};

} // namespace lightvr
