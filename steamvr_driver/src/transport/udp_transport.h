#pragma once

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>

#include "protocol/wire_protocol.h"
#include "protocol/udp_reassembler.h"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <thread>

namespace lightvr::transport {

class UdpTransport {
public:
    struct Callbacks {
        std::function<void(protocol::TransportKind kind, const protocol::HelloPayload& hello)> onHello;
        std::function<void(const protocol::ImuPosePayload& imu)> onImu;
        std::function<void(const protocol::ControlPayload& ctrl)> onControl;
        std::function<void(const protocol::HeartbeatPayload& hb)> onHeartbeat;
        std::function<void(const protocol::IdrRequestPayload& idr)> onIdrRequest;
    };

    UdpTransport(uint16_t udpPort, uint16_t discoveryPort, uint32_t sessionId);
    ~UdpTransport();

    bool Start(Callbacks callbacks);
    void Stop();

    void SetBeaconInfo(uint16_t adbPort, uint16_t flags, uint32_t suggestedW, uint32_t suggestedH);

    bool IsPeerAlive(protocol::TransportKind kind, uint64_t nowMs, uint64_t timeoutMs = 3000) const;

    bool SendToPeer(
        protocol::TransportKind kind,
        const protocol::PacketHeader& baseHdr,
        const uint8_t* payload,
        size_t payloadLen);

private:
    void RecvLoop();
    void BeaconLoop();
    void SendDirectedBeacons();
    void HandlePacket(
        const protocol::PacketHeader& hdr,
        const std::vector<uint8_t>& payload,
        const sockaddr_in& from);

    uint16_t udpPort_;
    uint16_t discoveryPort_;
    uint32_t sessionId_;
    Callbacks callbacks_;

    SOCKET dataSock_ = INVALID_SOCKET;
    SOCKET beaconSock_ = INVALID_SOCKET;
    std::atomic<bool> running_{false};

    std::atomic<uint16_t> adbPort_{4048};
    std::atomic<uint16_t> beaconFlags_{0};
    std::atomic<uint32_t> suggestedW_{2400};
    std::atomic<uint32_t> suggestedH_{1080};

    struct PeerState {
        bool valid = false;
        sockaddr_in addr{};
        uint64_t lastSeenMs = 0;
        uint32_t clientNonce = 0;
    };

    mutable std::mutex peerMutex_;
    PeerState ncmPeer_;
    PeerState wifiPeer_;
    std::mutex sendMutex_;

    protocol::UdpReassembler reassembler_;
    std::thread recvThread_;
    std::thread beaconThread_;
};

uint64_t NowMs();
uint64_t NowUs();

} // namespace lightvr::transport
