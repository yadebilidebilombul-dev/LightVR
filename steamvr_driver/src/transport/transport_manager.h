#pragma once

#include "config/driver_config.h"
#include "protocol/wire_protocol.h"
#include "transport/adb_tcp_transport.h"
#include "transport/udp_transport.h"
#include "video/video_encoder.h"

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>

namespace lightvr::transport {

// Arbitrates active VR transport (UsbNcm > UsbAdb > WifiUdp), sends video/heartbeats, dispatches IMU/Control.
class TransportManager {
public:
    struct Callbacks {
        std::function<void(const protocol::ImuPosePayload&)> onImu;
        std::function<void(const protocol::ControlPayload&)> onControl;
        std::function<void(
            uint32_t streamW,
            uint32_t streamH,
            uint32_t fps,
            uint32_t bitrateKbps,
            uint8_t clientCodecMask,
            protocol::TransportKind activeTransport)> onStreamReconfigure;
        std::function<void()> onIdrRequested;
    };

    explicit TransportManager(const DriverConfig& config);
    ~TransportManager();

    bool Start(Callbacks callbacks, bool nvencReady, bool h264Ready);
    void Stop();

    void SendVideoPacket(const video::EncodedPacket& packet);
    void SetActiveCodec(protocol::VideoCodec codec);
    void SetIpdMm(float ipdMm);

    protocol::TransportKind ActiveTransport() const { return activeTransport_.load(); }
    uint32_t SessionId() const { return sessionId_; }

private:
    void OnPeerHello(protocol::TransportKind kind, const protocol::HelloPayload& hello);
    void MaintenanceLoop();
    void SendStreamConfigLocked(protocol::TransportKind target);
    void PromoteBestAvailableLocked(uint64_t nowMs);
    uint32_t BitrateForTransport(protocol::TransportKind kind) const;

    DriverConfig config_;
    Callbacks callbacks_;
    uint32_t sessionId_ = 1;
    bool wsaInitialized_ = false;

    std::unique_ptr<UdpTransport> udp_;
    std::unique_ptr<AdbTcpTransport> adb_;

    mutable std::mutex stateMutex_;
    std::atomic<protocol::TransportKind> activeTransport_{protocol::TransportKind::Unknown};
    std::atomic<protocol::VideoCodec> activeCodec_{protocol::VideoCodec::H264};
    std::atomic<float> ipdMm_{63.0f};
    std::atomic<uint32_t> frameSeq_{0};
    std::atomic<uint32_t> ctrlSeq_{0};

    protocol::HelloPayload lastHello_{};
    bool hasHello_ = false;
    uint32_t curStreamW_ = 1920;
    uint32_t curStreamH_ = 1080;
    uint32_t curFps_ = 90;

    std::atomic<bool> running_{false};
    std::thread maintenanceThread_;
};

} // namespace lightvr::transport
