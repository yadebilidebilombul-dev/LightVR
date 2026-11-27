#include "udp_transport.h"
#include "driverlog.h"

#include <iphlpapi.h>

#include <cstring>
#include <vector>

#ifndef SIO_UDP_CONNRESET
#define SIO_UDP_CONNRESET _WSAIOW(IOC_VENDOR, 12)
#endif

namespace lightvr::transport {

uint64_t NowMs() {
    using namespace std::chrono;
    return static_cast<uint64_t>(
        duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count());
}

uint64_t NowUs() {
    using namespace std::chrono;
    return static_cast<uint64_t>(
        duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count());
}

UdpTransport::UdpTransport(uint16_t udpPort, uint16_t discoveryPort, uint32_t sessionId)
    : udpPort_(udpPort), discoveryPort_(discoveryPort), sessionId_(sessionId) {}

UdpTransport::~UdpTransport() {
    Stop();
}

void UdpTransport::SetBeaconInfo(uint16_t adbPort, uint16_t flags, uint32_t suggestedW, uint32_t suggestedH) {
    adbPort_.store(adbPort);
    beaconFlags_.store(flags);
    suggestedW_.store(suggestedW);
    suggestedH_.store(suggestedH);
}

bool UdpTransport::Start(Callbacks callbacks) {
    if (running_.load()) return true;
    callbacks_ = std::move(callbacks);

    dataSock_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (dataSock_ == INVALID_SOCKET) {
        DriverLog("UdpTransport: Failed creating data socket (%d)", WSAGetLastError());
        return false;
    }

    // Disable WSAECONNRESET on unreachable UDP ICMP responses
    BOOL newBehavior = FALSE;
    DWORD bytesReturned = 0;
    WSAIoctl(dataSock_, SIO_UDP_CONNRESET, &newBehavior, sizeof(newBehavior), nullptr, 0, &bytesReturned, nullptr, nullptr);

    BOOL reuse = TRUE;
    setsockopt(dataSock_, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&reuse), sizeof(reuse));

    int rcvBuf = 1024 * 1024;
    int sndBuf = 1024 * 1024;
    setsockopt(dataSock_, SOL_SOCKET, SO_RCVBUF, reinterpret_cast<const char*>(&rcvBuf), sizeof(rcvBuf));
    setsockopt(dataSock_, SOL_SOCKET, SO_SNDBUF, reinterpret_cast<const char*>(&sndBuf), sizeof(sndBuf));

    DWORD rcvTimeoutMs = 100;
    setsockopt(dataSock_, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&rcvTimeoutMs), sizeof(rcvTimeoutMs));

    sockaddr_in bindAddr{};
    bindAddr.sin_family = AF_INET;
    bindAddr.sin_addr.s_addr = INADDR_ANY;
    bindAddr.sin_port = htons(udpPort_);
    if (bind(dataSock_, reinterpret_cast<const sockaddr*>(&bindAddr), sizeof(bindAddr)) == SOCKET_ERROR) {
        DriverLog("UdpTransport: bind(:%u) failed (%d)", udpPort_, WSAGetLastError());
        closesocket(dataSock_);
        dataSock_ = INVALID_SOCKET;
        return false;
    }

    beaconSock_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (beaconSock_ != INVALID_SOCKET) {
        BOOL bcast = TRUE;
        setsockopt(beaconSock_, SOL_SOCKET, SO_BROADCAST, reinterpret_cast<const char*>(&bcast), sizeof(bcast));
    }

    reassembler_.Reset();
    running_.store(true);
    recvThread_ = std::thread(&UdpTransport::RecvLoop, this);
    beaconThread_ = std::thread(&UdpTransport::BeaconLoop, this);
    DriverLog("UdpTransport: Listening on UDP :%u, beacons -> :%u", udpPort_, discoveryPort_);
    return true;
}

void UdpTransport::Stop() {
    if (!running_.exchange(false)) return;
    if (dataSock_ != INVALID_SOCKET) {
        closesocket(dataSock_);
        dataSock_ = INVALID_SOCKET;
    }
    if (beaconSock_ != INVALID_SOCKET) {
        closesocket(beaconSock_);
        beaconSock_ = INVALID_SOCKET;
    }
    if (recvThread_.joinable()) recvThread_.join();
    if (beaconThread_.joinable()) beaconThread_.join();

    std::lock_guard<std::mutex> lock(peerMutex_);
    ncmPeer_ = PeerState{};
    wifiPeer_ = PeerState{};
}

bool UdpTransport::IsPeerAlive(protocol::TransportKind kind, uint64_t nowMs, uint64_t timeoutMs) const {
    std::lock_guard<std::mutex> lock(peerMutex_);
    const PeerState& p = (kind == protocol::TransportKind::UsbNcm) ? ncmPeer_ : wifiPeer_;
    return p.valid && nowMs >= p.lastSeenMs && (nowMs - p.lastSeenMs) <= timeoutMs;
}

bool UdpTransport::SendToPeer(
    protocol::TransportKind kind,
    const protocol::PacketHeader& baseHdr,
    const uint8_t* payload,
    size_t payloadLen) {
    if (!running_.load() || dataSock_ == INVALID_SOCKET) return false;

    sockaddr_in target{};
    {
        std::lock_guard<std::mutex> lock(peerMutex_);
        const PeerState& p = (kind == protocol::TransportKind::UsbNcm) ? ncmPeer_ : wifiPeer_;
        if (!p.valid) return false;
        target = p.addr;
    }

    protocol::PacketHeader h = baseHdr;
    h.sessionId = sessionId_;

    std::vector<std::vector<uint8_t>> dgrams;
    if (!protocol::FragmentForUdp(h, payload, payloadLen, dgrams)) {
        return false;
    }

    std::lock_guard<std::mutex> lock(sendMutex_);
    for (const auto& d : dgrams) {
        const int sent = sendto(
            dataSock_,
            reinterpret_cast<const char*>(d.data()),
            static_cast<int>(d.size()),
            0,
            reinterpret_cast<const sockaddr*>(&target),
            sizeof(target));
        if (sent == SOCKET_ERROR) {
            return false;
        }
    }
    return true;
}

void UdpTransport::RecvLoop() {
    std::vector<uint8_t> rxBuf(2048);
    while (running_.load()) {
        sockaddr_in from{};
        int fromLen = sizeof(from);
        const int n = recvfrom(
            dataSock_,
            reinterpret_cast<char*>(rxBuf.data()),
            static_cast<int>(rxBuf.size()),
            0,
            reinterpret_cast<sockaddr*>(&from),
            &fromLen);
        if (n <= 0) {
            continue;
        }

        protocol::ReassembledPacket pkt;
        bool dropped = false;
        uint32_t droppedSeq = 0;
        if (reassembler_.PushDatagram(rxBuf.data(), static_cast<size_t>(n), NowMs(), pkt, dropped, droppedSeq)) {
            HandlePacket(pkt.header, pkt.payload, from);
        }
    }
}

void UdpTransport::HandlePacket(
    const protocol::PacketHeader& hdr,
    const std::vector<uint8_t>& payload,
    const sockaddr_in& from) {
    const uint64_t now = NowMs();

    auto updatePeerIfMatches = [&](PeerState& p) {
        if (p.valid && p.addr.sin_addr.s_addr == from.sin_addr.s_addr && p.addr.sin_port == from.sin_port) {
            p.lastSeenMs = now;
            return true;
        }
        return false;
    };

    if (hdr.type == protocol::MsgType::Hello) {
        protocol::HelloPayload hello{};
        if (!protocol::DecodeHello(payload.data(), payload.size(), hello)) return;

        const protocol::TransportKind kind =
            (hello.transportKind == protocol::TransportKind::UsbNcm)
                ? protocol::TransportKind::UsbNcm
                : protocol::TransportKind::WifiUdp;
        bool isNewPeer = false;
        {
            std::lock_guard<std::mutex> lock(peerMutex_);
            PeerState& dst = (kind == protocol::TransportKind::UsbNcm) ? ncmPeer_ : wifiPeer_;
            isNewPeer = !dst.valid ||
                        dst.addr.sin_addr.s_addr != from.sin_addr.s_addr ||
                        dst.addr.sin_port != from.sin_port ||
                        dst.clientNonce != hello.clientNonce;
            dst.valid = true;
            dst.addr = from;
            dst.lastSeenMs = now;
            dst.clientNonce = hello.clientNonce;
        }
        if (isNewPeer) {
            char ipStr[INET_ADDRSTRLEN]{};
            inet_ntop(AF_INET, &from.sin_addr, ipStr, sizeof(ipStr));
            DriverLog("UdpTransport: HELLO (%s) from %s:%u (%ux%u @ %uHz)",
                      protocol::TransportKindName(kind), ipStr, ntohs(from.sin_port),
                      hello.screenWidth, hello.screenHeight, hello.refreshRateHz);
        }
        if (callbacks_.onHello) callbacks_.onHello(kind, hello);
        return;
    }

    // Refresh peer timestamp cleanly on any inbound traffic
    {
        std::lock_guard<std::mutex> lock(peerMutex_);
        if (!updatePeerIfMatches(ncmPeer_)) {
            updatePeerIfMatches(wifiPeer_);
        }
    }

    switch (hdr.type) {
        case protocol::MsgType::ImuPose: {
            protocol::ImuPosePayload imu{};
            if (protocol::DecodeImuPose(payload.data(), payload.size(), imu) && callbacks_.onImu) {
                callbacks_.onImu(imu);
            }
            break;
        }
        case protocol::MsgType::Control: {
            protocol::ControlPayload ctrl{};
            if (protocol::DecodeControl(payload.data(), payload.size(), ctrl) && callbacks_.onControl) {
                callbacks_.onControl(ctrl);
            }
            break;
        }
        case protocol::MsgType::Heartbeat: {
            protocol::HeartbeatPayload hb{};
            if (protocol::DecodeHeartbeat(payload.data(), payload.size(), hb) && callbacks_.onHeartbeat) {
                callbacks_.onHeartbeat(hb);
            }
            break;
        }
        case protocol::MsgType::IdrRequest: {
            protocol::IdrRequestPayload idr{};
            if (protocol::DecodeIdrRequest(payload.data(), payload.size(), idr) && callbacks_.onIdrRequest) {
                callbacks_.onIdrRequest(idr);
            }
            break;
        }
        default:
            break;
    }
}

void UdpTransport::BeaconLoop() {
    while (running_.load()) {
        SendDirectedBeacons();
        for (int i = 0; i < 10 && running_.load(); ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
}

void UdpTransport::SendDirectedBeacons() {
    if (beaconSock_ == INVALID_SOCKET) return;

    protocol::DiscoveryBeaconPayload beacon{};
    beacon.pcUdpPort = udpPort_;
    beacon.adbTcpPort = adbPort_.load();
    beacon.driverVersion = protocol::kProtocolVersion;
    beacon.flags = beaconFlags_.load();
    beacon.suggestedStreamWidth = suggestedW_.load();
    beacon.suggestedStreamHeight = suggestedH_.load();

    std::vector<uint8_t> payload;
    protocol::EncodeDiscoveryBeacon(beacon, payload);

    protocol::PacketHeader hdr{};
    hdr.type = protocol::MsgType::DiscoveryBeacon;
    hdr.sessionId = sessionId_;
    hdr.timestampUs = NowUs();

    std::vector<uint8_t> pkt;
    if (!protocol::BuildSinglePacket(hdr, payload.data(), payload.size(), pkt)) return;

    std::vector<uint32_t> targets;
    targets.push_back(INADDR_BROADCAST);

    ULONG bufLen = 16384;
    std::vector<uint8_t> adapterBuf(bufLen);
    auto* addrs = reinterpret_cast<PIP_ADAPTER_ADDRESSES>(adapterBuf.data());
    DWORD rc = GetAdaptersAddresses(AF_INET, GAA_FLAG_INCLUDE_PREFIX, nullptr, addrs, &bufLen);
    if (rc == ERROR_BUFFER_OVERFLOW) {
        adapterBuf.resize(bufLen);
        addrs = reinterpret_cast<PIP_ADAPTER_ADDRESSES>(adapterBuf.data());
        rc = GetAdaptersAddresses(AF_INET, GAA_FLAG_INCLUDE_PREFIX, nullptr, addrs, &bufLen);
    }

    if (rc == NO_ERROR) {
        for (auto* a = addrs; a != nullptr; a = a->Next) {
            if (a->OperStatus != IfOperStatusUp || a->IfType == IF_TYPE_SOFTWARE_LOOPBACK) {
                continue;
            }
            for (auto* ua = a->FirstUnicastAddress; ua != nullptr; ua = ua->Next) {
                if (!ua->Address.lpSockaddr || ua->Address.lpSockaddr->sa_family != AF_INET) continue;
                auto* sin = reinterpret_cast<sockaddr_in*>(ua->Address.lpSockaddr);
                const uint32_t ipHost = ntohl(sin->sin_addr.s_addr);
                const uint8_t prefixLen = ua->OnLinkPrefixLength;
                const uint32_t maskHost = (prefixLen == 0) ? 0u : (prefixLen >= 32 ? 0xFFFFFFFFu : (~0u << (32 - prefixLen)));
                const uint32_t bcastNet = htonl(ipHost | ~maskHost);
                bool seen = false;
                for (uint32_t existing : targets) {
                    if (existing == bcastNet) { seen = true; break; }
                }
                if (!seen) targets.push_back(bcastNet);
            }
        }
    }

    for (uint32_t bcastAddr : targets) {
        sockaddr_in dst{};
        dst.sin_family = AF_INET;
        dst.sin_port = htons(discoveryPort_);
        dst.sin_addr.s_addr = bcastAddr;
        sendto(
            beaconSock_,
            reinterpret_cast<const char*>(pkt.data()),
            static_cast<int>(pkt.size()),
            0,
            reinterpret_cast<const sockaddr*>(&dst),
            sizeof(dst));
    }
}

} // namespace lightvr::transport
