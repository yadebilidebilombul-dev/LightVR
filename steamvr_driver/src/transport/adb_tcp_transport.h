#pragma once

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>

#include "protocol/wire_protocol.h"

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace lightvr::transport {

// Manages PC-initiated `adb forward` watchdog + single-write TCP framing on loopback port 4048.
class AdbTcpTransport {
public:
    struct Callbacks {
        std::function<void(const protocol::HelloPayload& hello)> onHello;
        std::function<void(const protocol::ImuPosePayload& imu)> onImu;
        std::function<void(const protocol::ControlPayload& ctrl)> onControl;
        std::function<void(const protocol::HeartbeatPayload& hb)> onHeartbeat;
        std::function<void(const protocol::IdrRequestPayload& idr)> onIdrRequest;
        std::function<void()> onDisconnected;
    };

    AdbTcpTransport(uint16_t adbTcpPort, uint32_t sessionId, std::string adbPathOverride, bool enableWatchdog);
    ~AdbTcpTransport();

    bool Start(Callbacks callbacks);
    void Stop();

    bool IsConnected() const { return handshakeComplete_.load(); }
    bool IsAlive(uint64_t nowMs, uint64_t timeoutMs = 3000) const;

    // Queues control packet (never dropped) or latest video frame (replaces older unsent video frame).
    bool SendMessage(
        const protocol::PacketHeader& baseHdr,
        const uint8_t* payload,
        size_t payloadLen,
        bool isVideoFrame);

private:
    std::string ResolveAdbPath() const;
    bool RunAdbCommand(const std::string& args, std::string& outStdout, uint32_t timeoutMs) const;
    std::string FindAuthorizedDeviceSerial() const;

    void WatchdogLoop();
    bool TryConnectLoopback();
    void CloseSocket();

    void RecvLoop();
    void SendLoop();
    bool SendAll(SOCKET sock, const uint8_t* data, size_t len);
    bool RecvExact(SOCKET sock, uint8_t* dst, size_t len);
    void HandleIncomingMessage(const protocol::PacketHeader& hdr, const std::vector<uint8_t>& payload);

    uint16_t adbTcpPort_;
    uint32_t sessionId_;
    std::string adbPathOverride_;
    bool enableWatchdog_;
    Callbacks callbacks_;

    std::atomic<bool> running_{false};
    std::atomic<bool> socketOpen_{false};
    std::atomic<bool> handshakeComplete_{false};
    std::atomic<uint64_t> lastSeenMs_{0};

    mutable std::mutex sockMutex_;
    SOCKET sock_ = INVALID_SOCKET;

    std::mutex sendMutex_;
    std::condition_variable sendCv_;
    std::deque<std::vector<uint8_t>> controlQueue_;
    std::vector<uint8_t> pendingVideoFrame_;
    bool hasPendingVideo_ = false;

    std::thread watchdogThread_;
    std::thread recvThread_;
    std::thread sendThread_;
};

} // namespace lightvr::transport
