#include "transport_manager.h"
#include "driverlog.h"

#include <random>

namespace lightvr::transport {

TransportManager::TransportManager(const DriverConfig& config)
    : config_(config) {
    ipdMm_.store(config.ipdMm);
    curStreamW_ = config.windowWidth;
    curStreamH_ = config.windowHeight;
    curFps_ = config.targetFps;

    std::random_device rd;
    uint32_t sid = rd();
    if (sid == 0) sid = 0x4C560002u;
    sessionId_ = sid;
}

TransportManager::~TransportManager() {
    Stop();
}

bool TransportManager::Start(Callbacks callbacks, bool nvencReady, bool h264Ready) {
    if (running_.load()) return true;
    callbacks_ = std::move(callbacks);

    WSADATA wsa{};
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        DriverLog("TransportManager: WSAStartup failed");
        return false;
    }
    wsaInitialized_ = true;

    activeCodec_.store(h264Ready ? protocol::VideoCodec::H264 : protocol::VideoCodec::Jpeg);

    udp_ = std::make_unique<UdpTransport>(config_.udpPort, config_.discoveryPort, sessionId_);
    const uint16_t beaconFlags = (nvencReady ? protocol::kBeaconFlagNvencReady : 0u) |
                                 (h264Ready ? protocol::kBeaconFlagMfReady : 0u);
    udp_->SetBeaconInfo(config_.adbTcpPort, beaconFlags, config_.windowWidth, config_.windowHeight);

    UdpTransport::Callbacks udpCb;
    udpCb.onHello = [this](protocol::TransportKind kind, const protocol::HelloPayload& hello) {
        OnPeerHello(kind, hello);
    };
    udpCb.onImu = [this](const protocol::ImuPosePayload& imu) {
        if (callbacks_.onImu) callbacks_.onImu(imu);
    };
    udpCb.onControl = [this](const protocol::ControlPayload& ctrl) {
        if (ctrl.action == static_cast<uint32_t>(protocol::ControlAction::SetIpd)) {
            SetIpdMm(ctrl.f0);
        }
        if (callbacks_.onControl) callbacks_.onControl(ctrl);
    };
    auto echoHeartbeat = [this](const protocol::HeartbeatPayload& hb) {
        if (hb.echoTimestampUs == 0) return;
        std::vector<uint8_t> replyBuf;
        protocol::EncodeHeartbeat(hb, replyBuf);
        protocol::PacketHeader hdr{};
        hdr.type = protocol::MsgType::Heartbeat;
        hdr.seq = ++ctrlSeq_;
        hdr.timestampUs = NowUs();
        std::lock_guard<std::mutex> lock(stateMutex_);
        const auto kind = activeTransport_.load();
        if (kind == protocol::TransportKind::UsbAdb && adb_) {
            adb_->SendMessage(hdr, replyBuf.data(), replyBuf.size(), false);
        } else if ((kind == protocol::TransportKind::UsbNcm || kind == protocol::TransportKind::WifiUdp) && udp_) {
            udp_->SendToPeer(kind, hdr, replyBuf.data(), replyBuf.size());
        }
    };
    udpCb.onHeartbeat = echoHeartbeat;
    udpCb.onIdrRequest = [this](const protocol::IdrRequestPayload& /*idr*/) {
        if (callbacks_.onIdrRequested) callbacks_.onIdrRequested();
    };
    udp_->Start(std::move(udpCb));

    adb_ = std::make_unique<AdbTcpTransport>(
        config_.adbTcpPort, sessionId_, config_.adbExePath, config_.enableAdbWatchdog);
    AdbTcpTransport::Callbacks adbCb;
    adbCb.onHello = [this](const protocol::HelloPayload& hello) {
        OnPeerHello(protocol::TransportKind::UsbAdb, hello);
    };
    adbCb.onImu = [this](const protocol::ImuPosePayload& imu) {
        if (callbacks_.onImu) callbacks_.onImu(imu);
    };
    adbCb.onControl = [this](const protocol::ControlPayload& ctrl) {
        if (ctrl.action == static_cast<uint32_t>(protocol::ControlAction::SetIpd)) {
            SetIpdMm(ctrl.f0);
        }
        if (callbacks_.onControl) callbacks_.onControl(ctrl);
    };
    adbCb.onHeartbeat = echoHeartbeat;
    adbCb.onIdrRequest = [this](const protocol::IdrRequestPayload& /*idr*/) {
        if (callbacks_.onIdrRequested) callbacks_.onIdrRequested();
    };
    adbCb.onDisconnected = [this]() {
        std::lock_guard<std::mutex> lock(stateMutex_);
        if (activeTransport_.load() == protocol::TransportKind::UsbAdb) {
            PromoteBestAvailableLocked(NowMs());
        }
    };
    adb_->Start(std::move(adbCb));

    running_.store(true);
    maintenanceThread_ = std::thread(&TransportManager::MaintenanceLoop, this);
    return true;
}

void TransportManager::Stop() {
    if (!running_.exchange(false)) return;
    if (maintenanceThread_.joinable()) maintenanceThread_.join();
    if (adb_) {
        adb_->Stop();
        adb_.reset();
    }
    if (udp_) {
        udp_->Stop();
        udp_.reset();
    }
    activeTransport_.store(protocol::TransportKind::Unknown);
    if (wsaInitialized_) {
        WSACleanup();
        wsaInitialized_ = false;
    }
}

uint32_t TransportManager::BitrateForTransport(protocol::TransportKind kind) const {
    return (kind == protocol::TransportKind::UsbNcm || kind == protocol::TransportKind::UsbAdb)
        ? config_.usbBitrateKbps
        : config_.wifiBitrateKbps;
}

void TransportManager::OnPeerHello(protocol::TransportKind kind, const protocol::HelloPayload& hello) {
    bool notifyReconfig = false;
    bool requestIdr = false;
    protocol::TransportKind chosen = activeTransport_.load();
    uint32_t streamW = 0;
    uint32_t streamH = 0;
    uint32_t fps = config_.targetFps;
    uint32_t bitrateKbps = BitrateForTransport(kind);
    uint8_t codecMask = hello.codecMask;

    {
        std::lock_guard<std::mutex> lock(stateMutex_);
        const auto dims = protocol::ComputeStreamDimensions(
            hello.screenWidth,
            hello.screenHeight,
            config_.renderScale,
            config_.streamWidthOverride,
            config_.streamHeightOverride);

        const uint32_t newFps = (hello.refreshRateHz >= 30 && hello.refreshRateHz <= 144)
            ? std::min<uint32_t>(config_.targetFps, hello.refreshRateHz)
            : config_.targetFps;

        const bool clientRestarted = !hasHello_ || (lastHello_.clientNonce != hello.clientNonce);
        const bool formatChanged = !hasHello_ ||
                                   (curStreamW_ != dims.width) ||
                                   (curStreamH_ != dims.height) ||
                                   (curFps_ != newFps) ||
                                   (lastHello_.codecMask != hello.codecMask);

        const protocol::TransportKind current = activeTransport_.load();
        const bool promotesOrMatches =
            (current == protocol::TransportKind::Unknown) ||
            (protocol::TransportPriority(kind) > protocol::TransportPriority(current)) ||
            (kind == current && (clientRestarted || formatChanged));

        if (promotesOrMatches) {
            lastHello_ = hello;
            hasHello_ = true;
            curStreamW_ = dims.width;
            curStreamH_ = dims.height;
            curFps_ = newFps;

            if (current != kind) {
                DriverLog("TransportManager: Switching active transport %s -> %s",
                          protocol::TransportKindName(current),
                          protocol::TransportKindName(kind));
            }
            activeTransport_.store(kind);
            chosen = kind;
            notifyReconfig = (current != kind) || formatChanged || clientRestarted;
            requestIdr = (current != kind) || clientRestarted;
        }

        streamW = curStreamW_;
        streamH = curStreamH_;
        fps = curFps_;
        bitrateKbps = BitrateForTransport(chosen);
        SendStreamConfigLocked(kind);
    }

    if (notifyReconfig && callbacks_.onStreamReconfigure) {
        callbacks_.onStreamReconfigure(streamW, streamH, fps, bitrateKbps, codecMask, chosen);
    }
    if (requestIdr && callbacks_.onIdrRequested) {
        callbacks_.onIdrRequested();
    }
}

void TransportManager::SendStreamConfigLocked(protocol::TransportKind target) {
    protocol::StreamConfigPayload sc{};
    sc.streamWidth = curStreamW_;
    sc.streamHeight = curStreamH_;
    sc.targetFps = static_cast<uint16_t>(curFps_);
    sc.activeCodec = activeCodec_.load();
    sc.activeTransport = activeTransport_.load();
    sc.bitrateKbps = BitrateForTransport(sc.activeTransport);
    sc.ipdMm = ipdMm_.load();

    std::vector<uint8_t> payload;
    protocol::EncodeStreamConfig(sc, payload);

    protocol::PacketHeader hdr{};
    hdr.type = protocol::MsgType::StreamConfig;
    hdr.subType = static_cast<uint8_t>(sc.activeCodec);
    hdr.seq = ++ctrlSeq_;
    hdr.timestampUs = NowUs();

    if (target == protocol::TransportKind::UsbAdb && adb_) {
        adb_->SendMessage(hdr, payload.data(), payload.size(), false);
    } else if ((target == protocol::TransportKind::UsbNcm || target == protocol::TransportKind::WifiUdp) && udp_) {
        udp_->SendToPeer(target, hdr, payload.data(), payload.size());
    }
}

void TransportManager::PromoteBestAvailableLocked(uint64_t nowMs) {
    protocol::TransportKind best = protocol::TransportKind::Unknown;
    if (udp_ && udp_->IsPeerAlive(protocol::TransportKind::UsbNcm, nowMs)) {
        best = protocol::TransportKind::UsbNcm;
    } else if (adb_ && adb_->IsAlive(nowMs)) {
        best = protocol::TransportKind::UsbAdb;
    } else if (udp_ && udp_->IsPeerAlive(protocol::TransportKind::WifiUdp, nowMs)) {
        best = protocol::TransportKind::WifiUdp;
    }

    const protocol::TransportKind prev = activeTransport_.load();
    if (best != prev) {
        activeTransport_.store(best);
        DriverLog("TransportManager: Failover/promotion %s -> %s",
                  protocol::TransportKindName(prev), protocol::TransportKindName(best));
        if (best != protocol::TransportKind::Unknown && hasHello_) {
            SendStreamConfigLocked(best);
            if (callbacks_.onStreamReconfigure) {
                callbacks_.onStreamReconfigure(
                    curStreamW_, curStreamH_, curFps_,
                    BitrateForTransport(best), lastHello_.codecMask, best);
            }
            if (callbacks_.onIdrRequested) {
                callbacks_.onIdrRequested();
            }
        }
    }
}

void TransportManager::MaintenanceLoop() {
    while (running_.load()) {
        for (int i = 0; i < 5 && running_.load(); ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        if (!running_.load()) break;

        const uint64_t nowMs = NowMs();
        protocol::TransportKind active = activeTransport_.load();

        {
            std::lock_guard<std::mutex> lock(stateMutex_);
            bool activeAlive = false;
            if (active == protocol::TransportKind::UsbNcm && udp_) {
                activeAlive = udp_->IsPeerAlive(protocol::TransportKind::UsbNcm, nowMs);
            } else if (active == protocol::TransportKind::UsbAdb && adb_) {
                activeAlive = adb_->IsAlive(nowMs);
            } else if (active == protocol::TransportKind::WifiUdp && udp_) {
                activeAlive = udp_->IsPeerAlive(protocol::TransportKind::WifiUdp, nowMs);
            }

            if (!activeAlive && active != protocol::TransportKind::Unknown) {
                PromoteBestAvailableLocked(nowMs);
            }

            active = activeTransport_.load();
            if (active != protocol::TransportKind::Unknown) {
                protocol::HeartbeatPayload hb{};
                hb.echoTimestampUs = NowUs();
                std::vector<uint8_t> payload;
                protocol::EncodeHeartbeat(hb, payload);

                protocol::PacketHeader hdr{};
                hdr.type = protocol::MsgType::Heartbeat;
                hdr.seq = ++ctrlSeq_;
                hdr.timestampUs = NowUs();

                if (active == protocol::TransportKind::UsbAdb && adb_) {
                    adb_->SendMessage(hdr, payload.data(), payload.size(), false);
                } else if (udp_) {
                    udp_->SendToPeer(active, hdr, payload.data(), payload.size());
                }
            }
        }
    }
}

void TransportManager::SetActiveCodec(protocol::VideoCodec codec) {
    const auto prev = activeCodec_.exchange(codec);
    if (prev != codec) {
        std::lock_guard<std::mutex> lock(stateMutex_);
        const auto active = activeTransport_.load();
        if (active != protocol::TransportKind::Unknown && hasHello_) {
            SendStreamConfigLocked(active);
        }
    }
}

void TransportManager::SetIpdMm(float ipdMm) {
    ipdMm_.store(ipdMm);
}

void TransportManager::SendVideoPacket(const video::EncodedPacket& packet) {
    const protocol::TransportKind active = activeTransport_.load();
    if (active == protocol::TransportKind::Unknown || packet.data.empty()) return;

    if (packet.codec != activeCodec_.load()) {
        SetActiveCodec(packet.codec);
    }

    protocol::PacketHeader hdr{};
    hdr.type = protocol::MsgType::VideoFrame;
    hdr.subType = static_cast<uint8_t>(packet.codec);
    hdr.flags = (packet.isKeyframe ? protocol::kVideoFlagKeyframe : 0u) |
                (packet.hasCsd ? protocol::kVideoFlagCsd : 0u);
    hdr.seq = ++frameSeq_;
    hdr.timestampUs = packet.timestampUs;

    if (active == protocol::TransportKind::UsbAdb && adb_) {
        adb_->SendMessage(hdr, packet.data.data(), packet.data.size(), true);
    } else if (udp_) {
        udp_->SendToPeer(active, hdr, packet.data.data(), packet.data.size());
    }
}

} // namespace lightvr::transport
