#include "adb_tcp_transport.h"
#include "udp_transport.h"
#include "driverlog.h"

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <sstream>

namespace lightvr::transport {

AdbTcpTransport::AdbTcpTransport(
    uint16_t adbTcpPort,
    uint32_t sessionId,
    std::string adbPathOverride,
    bool enableWatchdog)
    : adbTcpPort_(adbTcpPort),
      sessionId_(sessionId),
      adbPathOverride_(std::move(adbPathOverride)),
      enableWatchdog_(enableWatchdog) {}

AdbTcpTransport::~AdbTcpTransport() {
    Stop();
}

bool AdbTcpTransport::Start(Callbacks callbacks) {
    if (running_.load()) return true;
    callbacks_ = std::move(callbacks);
    running_.store(true);
    watchdogThread_ = std::thread(&AdbTcpTransport::WatchdogLoop, this);
    return true;
}

void AdbTcpTransport::Stop() {
    if (!running_.exchange(false)) return;
    CloseSocket();
    {
        std::lock_guard<std::mutex> lock(sendMutex_);
        sendCv_.notify_all();
    }
    if (recvThread_.joinable()) recvThread_.join();
    if (sendThread_.joinable()) sendThread_.join();
    if (watchdogThread_.joinable()) watchdogThread_.join();
}

bool AdbTcpTransport::IsAlive(uint64_t nowMs, uint64_t timeoutMs) const {
    if (!handshakeComplete_.load()) return false;
    const uint64_t last = lastSeenMs_.load();
    return nowMs >= last && (nowMs - last) <= timeoutMs;
}

std::string AdbTcpTransport::ResolveAdbPath() const {
    if (!adbPathOverride_.empty()) {
        if (GetFileAttributesA(adbPathOverride_.c_str()) != INVALID_FILE_ATTRIBUTES) {
            return adbPathOverride_;
        }
    }

    char found[MAX_PATH]{};
    if (SearchPathA(nullptr, "adb.exe", nullptr, MAX_PATH, found, nullptr) > 0) {
        return std::string(found);
    }

    char localAppData[MAX_PATH]{};
    if (GetEnvironmentVariableA("LOCALAPPDATA", localAppData, MAX_PATH) > 0) {
        std::string candidate = std::string(localAppData) + "\\Android\\Sdk\\platform-tools\\adb.exe";
        if (GetFileAttributesA(candidate.c_str()) != INVALID_FILE_ATTRIBUTES) {
            return candidate;
        }
    }
    return "adb.exe";
}

bool AdbTcpTransport::RunAdbCommand(const std::string& args, std::string& outStdout, uint32_t timeoutMs) const {
    outStdout.clear();
    const std::string adbExe = ResolveAdbPath();
    std::string cmd = "\"" + adbExe + "\" " + args;

    SECURITY_ATTRIBUTES sa{};
    sa.nLength = sizeof(sa);
    sa.bInheritHandle = TRUE;

    HANDLE readPipe = nullptr;
    HANDLE writePipe = nullptr;
    if (!CreatePipe(&readPipe, &writePipe, &sa, 0)) {
        return false;
    }
    SetHandleInformation(readPipe, HANDLE_FLAG_INHERIT, 0);

    STARTUPINFOA si{};
    si.cb = sizeof(si);
    si.dwFlags = STARTF_USESHOWWINDOW | STARTF_USESTDHANDLES;
    si.wShowWindow = SW_HIDE;
    si.hStdOutput = writePipe;
    si.hStdError = writePipe;

    PROCESS_INFORMATION pi{};
    std::vector<char> mutableCmd(cmd.begin(), cmd.end());
    mutableCmd.push_back('\0');

    const BOOL created = CreateProcessA(
        nullptr,
        mutableCmd.data(),
        nullptr,
        nullptr,
        TRUE,
        CREATE_NO_WINDOW,
        nullptr,
        nullptr,
        &si,
        &pi);

    CloseHandle(writePipe);
    if (!created) {
        CloseHandle(readPipe);
        return false;
    }

    const uint64_t startMs = NowMs();
    while (running_.load()) {
        DWORD avail = 0;
        if (PeekNamedPipe(readPipe, nullptr, 0, nullptr, &avail, nullptr) && avail > 0) {
            char tmp[1024];
            DWORD got = 0;
            if (ReadFile(readPipe, tmp, sizeof(tmp), &got, nullptr) && got > 0) {
                outStdout.append(tmp, got);
            }
        }

        if (WaitForSingleObject(pi.hProcess, 40) == WAIT_OBJECT_0) {
            break;
        }
        if ((NowMs() - startMs) >= timeoutMs) {
            TerminateProcess(pi.hProcess, 1);
            CloseHandle(readPipe);
            CloseHandle(pi.hThread);
            CloseHandle(pi.hProcess);
            return false;
        }
    }

    if (!running_.load()) {
        TerminateProcess(pi.hProcess, 1);
        CloseHandle(readPipe);
        CloseHandle(pi.hThread);
        CloseHandle(pi.hProcess);
        return false;
    }

    DWORD avail = 0;
    while (PeekNamedPipe(readPipe, nullptr, 0, nullptr, &avail, nullptr) && avail > 0) {
        char tmp[1024];
        DWORD got = 0;
        if (!ReadFile(readPipe, tmp, sizeof(tmp), &got, nullptr) || got == 0) break;
        outStdout.append(tmp, got);
    }

    DWORD exitCode = 1;
    GetExitCodeProcess(pi.hProcess, &exitCode);
    CloseHandle(readPipe);
    CloseHandle(pi.hThread);
    CloseHandle(pi.hProcess);
    return exitCode == 0;
}

std::string AdbTcpTransport::FindAuthorizedDeviceSerial() const {
    std::string out;
    if (!RunAdbCommand("devices", out, 1800)) return "";
    std::istringstream iss(out);
    std::string line;
    while (std::getline(iss, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        const size_t tab = line.find('\t');
        if (tab == std::string::npos) continue;
        const std::string serial = line.substr(0, tab);
        const std::string state = line.substr(tab + 1);
        if (state == "device" && !serial.empty()) {
            return serial;
        }
    }
    return "";
}

bool AdbTcpTransport::TryConnectLoopback() {
    SOCKET s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (s == INVALID_SOCKET) return false;

    u_long nonBlocking = 1;
    ioctlsocket(s, FIONBIO, &nonBlocking);

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(adbTcpPort_);
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);

    int rc = connect(s, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr));
    if (rc == SOCKET_ERROR) {
        const int err = WSAGetLastError();
        if (err != WSAEWOULDBLOCK) {
            closesocket(s);
            return false;
        }
        fd_set wfds;
        FD_ZERO(&wfds);
        FD_SET(s, &wfds);
        timeval tv{0, 400000}; // 400ms
        rc = select(0, nullptr, &wfds, nullptr, &tv);
        if (rc <= 0) {
            closesocket(s);
            return false;
        }
        int soErr = 0;
        int optLen = sizeof(soErr);
        getsockopt(s, SOL_SOCKET, SO_ERROR, reinterpret_cast<char*>(&soErr), &optLen);
        if (soErr != 0) {
            closesocket(s);
            return false;
        }
    }

    nonBlocking = 0;
    ioctlsocket(s, FIONBIO, &nonBlocking);

    BOOL nodelay = TRUE;
    setsockopt(s, IPPROTO_TCP, TCP_NODELAY, reinterpret_cast<const char*>(&nodelay), sizeof(nodelay));
    BOOL keepalive = TRUE;
    setsockopt(s, SOL_SOCKET, SO_KEEPALIVE, reinterpret_cast<const char*>(&keepalive), sizeof(keepalive));

    int sndBuf = 512 * 1024;
    int rcvBuf = 256 * 1024;
    setsockopt(s, SOL_SOCKET, SO_SNDBUF, reinterpret_cast<const char*>(&sndBuf), sizeof(sndBuf));
    setsockopt(s, SOL_SOCKET, SO_RCVBUF, reinterpret_cast<const char*>(&rcvBuf), sizeof(rcvBuf));

    DWORD rcvTimeoutMs = 200;
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&rcvTimeoutMs), sizeof(rcvTimeoutMs));

    std::lock_guard<std::mutex> lock(sockMutex_);
    sock_ = s;
    return true;
}

void AdbTcpTransport::CloseSocket() {
    {
        std::lock_guard<std::mutex> lock(sockMutex_);
        if (sock_ != INVALID_SOCKET) {
            shutdown(sock_, SD_BOTH);
            closesocket(sock_);
            sock_ = INVALID_SOCKET;
        }
    }
    const bool wasHandshaked = handshakeComplete_.exchange(false);
    socketOpen_.store(false);
    {
        std::lock_guard<std::mutex> lock(sendMutex_);
        controlQueue_.clear();
        pendingVideoFrame_.clear();
        hasPendingVideo_ = false;
        sendCv_.notify_all();
    }
    if (wasHandshaked && callbacks_.onDisconnected) {
        callbacks_.onDisconnected();
    }
}

void AdbTcpTransport::WatchdogLoop() {
    DriverLog("AdbTcpTransport: Watchdog started (port=%u, adbWatchdog=%d)", adbTcpPort_, enableWatchdog_ ? 1 : 0);
    while (running_.load()) {
        if (!socketOpen_.load()) {
            if (recvThread_.joinable()) recvThread_.join();
            if (sendThread_.joinable()) sendThread_.join();

            bool tunnelReady = true;
            if (enableWatchdog_) {
                const std::string serial = FindAuthorizedDeviceSerial();
                if (!serial.empty()) {
                    std::string out;
                    const std::string fwdCmd = "-s " + serial + " forward tcp:" +
                        std::to_string(adbTcpPort_) + " tcp:" + std::to_string(adbTcpPort_);
                    tunnelReady = RunAdbCommand(fwdCmd, out, 1800);
                } else {
                    tunnelReady = false;
                }
            }

            if (tunnelReady && running_.load() && TryConnectLoopback()) {
                socketOpen_.store(true);
                handshakeComplete_.store(false);
                lastSeenMs_.store(NowMs());
                recvThread_ = std::thread(&AdbTcpTransport::RecvLoop, this);
                sendThread_ = std::thread(&AdbTcpTransport::SendLoop, this);
                DriverLog("AdbTcpTransport: TCP connected to 127.0.0.1:%u, waiting for HELLO", adbTcpPort_);
            }
        }

        // Wait 1200ms between watchdog checks (responsive to Stop)
        for (int i = 0; i < 12 && running_.load(); ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
    CloseSocket();
    if (recvThread_.joinable()) recvThread_.join();
    if (sendThread_.joinable()) sendThread_.join();
    DriverLog("AdbTcpTransport: Watchdog stopped");
}

bool AdbTcpTransport::SendMessage(
    const protocol::PacketHeader& baseHdr,
    const uint8_t* payload,
    size_t payloadLen,
    bool isVideoFrame) {
    if (!socketOpen_.load()) return false;

    protocol::PacketHeader h = baseHdr;
    h.sessionId = sessionId_;

    std::vector<uint8_t> tcpFrame;
    if (!protocol::BuildTcpFrame(h, payload, payloadLen, tcpFrame)) {
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(sendMutex_);
        if (isVideoFrame) {
            pendingVideoFrame_ = std::move(tcpFrame);
            hasPendingVideo_ = true;
        } else {
            if (controlQueue_.size() >= 64) {
                controlQueue_.pop_front();
            }
            controlQueue_.push_back(std::move(tcpFrame));
        }
    }
    sendCv_.notify_one();
    return true;
}

bool AdbTcpTransport::SendAll(SOCKET s, const uint8_t* data, size_t len) {
    size_t sent = 0;
    while (sent < len && running_.load() && socketOpen_.load()) {
        const int rc = send(
            s,
            reinterpret_cast<const char*>(data + sent),
            static_cast<int>(len - sent),
            0);
        if (rc <= 0) return false;
        sent += static_cast<size_t>(rc);
    }
    return sent == len;
}

void AdbTcpTransport::SendLoop() {
    while (running_.load() && socketOpen_.load()) {
        std::vector<uint8_t> frameToSend;
        {
            std::unique_lock<std::mutex> lock(sendMutex_);
            sendCv_.wait(lock, [this]() {
                return !running_.load() || !socketOpen_.load() || !controlQueue_.empty() || hasPendingVideo_;
            });
            if (!running_.load() || !socketOpen_.load()) break;

            if (!controlQueue_.empty()) {
                frameToSend = std::move(controlQueue_.front());
                controlQueue_.pop_front();
            } else if (hasPendingVideo_) {
                frameToSend = std::move(pendingVideoFrame_);
                hasPendingVideo_ = false;
            }
        }

        if (!frameToSend.empty()) {
            SOCKET s = INVALID_SOCKET;
            {
                std::lock_guard<std::mutex> lock(sockMutex_);
                s = sock_;
            }
            if (s == INVALID_SOCKET || !SendAll(s, frameToSend.data(), frameToSend.size())) {
                DriverLog("AdbTcpTransport: send() failed, closing socket for watchdog recovery");
                CloseSocket();
                break;
            }
        }
    }
}

bool AdbTcpTransport::RecvExact(SOCKET s, uint8_t* dst, size_t len) {
    size_t got = 0;
    const uint64_t handshakeDeadline = lastSeenMs_.load() + 3000;
    while (got < len && running_.load() && socketOpen_.load()) {
        const int rc = recv(s, reinterpret_cast<char*>(dst + got), static_cast<int>(len - got), 0);
        if (rc > 0) {
            got += static_cast<size_t>(rc);
        } else if (rc == 0) {
            return false;
        } else {
            const int err = WSAGetLastError();
            if (err == WSAETIMEDOUT) {
                if (!handshakeComplete_.load() && NowMs() > handshakeDeadline) {
                    return false;
                }
                continue;
            }
            return false;
        }
    }
    return got == len;
}

void AdbTcpTransport::RecvLoop() {
    uint8_t lenBuf[4];
    std::vector<uint8_t> body;
    while (running_.load() && socketOpen_.load()) {
        SOCKET s = INVALID_SOCKET;
        {
            std::lock_guard<std::mutex> lock(sockMutex_);
            s = sock_;
        }
        if (s == INVALID_SOCKET) break;

        if (!RecvExact(s, lenBuf, sizeof(lenBuf))) {
            CloseSocket();
            break;
        }

        const uint32_t bodyLen = protocol::ReadU32LE(lenBuf);
        if (bodyLen < protocol::kHeaderSize || bodyLen > protocol::kMaxFrameBytes + protocol::kHeaderSize) {
            DriverLog("AdbTcpTransport: Invalid TCP frame length %u, dropping connection", bodyLen);
            CloseSocket();
            break;
        }

        body.resize(bodyLen);
        if (!RecvExact(s, body.data(), bodyLen)) {
            CloseSocket();
            break;
        }

        protocol::PacketHeader hdr{};
        if (!protocol::DecodeHeader(body.data(), body.size(), hdr)) {
            continue;
        }

        lastSeenMs_.store(NowMs());
        const size_t payloadOffset = protocol::kHeaderSize;
        const size_t payloadLen = body.size() - payloadOffset;
        std::vector<uint8_t> payload(body.begin() + payloadOffset, body.end());
        HandleIncomingMessage(hdr, payload);
    }
}

void AdbTcpTransport::HandleIncomingMessage(const protocol::PacketHeader& hdr, const std::vector<uint8_t>& payload) {
    if (hdr.type == protocol::MsgType::Hello) {
        protocol::HelloPayload hello{};
        if (!protocol::DecodeHello(payload.data(), payload.size(), hello)) return;
        handshakeComplete_.store(true);
        DriverLog("AdbTcpTransport: HELLO over USB-ADB (%ux%u @ %uHz)",
                  hello.screenWidth, hello.screenHeight, hello.refreshRateHz);
        if (callbacks_.onHello) callbacks_.onHello(hello);
        return;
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

} // namespace lightvr::transport
