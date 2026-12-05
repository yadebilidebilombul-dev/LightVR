#include "esp32_imu_receiver.h"
#include "../driverlog.h"

#include <cstring>
#include <cmath>

#pragma comment(lib, "Ws2_32.lib")

namespace lightvr::tracking {

// ---- helpers -------------------------------------------------------

static uint64_t ImuNowUs() {
    LARGE_INTEGER freq, now;
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&now);
    return static_cast<uint64_t>(now.QuadPart * 1'000'000ULL / freq.QuadPart);
}

static Quaternion NormalizeQuat(float w, float x, float y, float z) {
    const float len = std::sqrt(w*w + x*x + y*y + z*z);
    if (len < 1e-6f) return {1.f, 0.f, 0.f, 0.f};
    return { w/len, x/len, y/len, z/len };
}

// ---- Esp32ImuReceiver ---------------------------------------------

void Esp32ImuReceiver::Start() {
    if (running_.exchange(true)) return; // already running

    thread_ = std::thread(&Esp32ImuReceiver::ListenerThread, this);
    DriverLog("Esp32ImuReceiver: started listener on port %u", port_);
}

void Esp32ImuReceiver::Stop() {
    if (!running_.exchange(false)) return;
    // Thread will exit on its own next recv timeout.
    if (thread_.joinable()) thread_.join();
    DriverLog("Esp32ImuReceiver: stopped");
}

Quaternion Esp32ImuReceiver::GetRotation() const {
    // Seqlock read.
    for (int i = 0; i < 4; ++i) {
        const uint32_t s1 = state_.seq.load(std::memory_order_acquire);
        if (s1 & 1u) continue;
        float w = state_.qw, x = state_.qx, y = state_.qy, z = state_.qz;
        const uint32_t s2 = state_.seq.load(std::memory_order_acquire);
        if (s1 != s2) continue;
        return { w, x, y, z };
    }
    return {1.f, 0.f, 0.f, 0.f}; // fallback: identity
}

bool Esp32ImuReceiver::IsConnected() const {
    const uint64_t now_us = ImuNowUs();
    // Seqlock read of timestamp.
    for (int i = 0; i < 4; ++i) {
        const uint32_t s1 = state_.seq.load(std::memory_order_acquire);
        if (s1 & 1u) continue;
        const uint64_t ts = state_.timestamp_us;
        const uint32_t s2 = state_.seq.load(std::memory_order_acquire);
        if (s1 != s2) continue;
        if (ts == 0) return false;
        return (now_us - ts) < (staleness_ms_ * 1000ull);
    }
    return false;
}

void Esp32ImuReceiver::ListenerThread() {
    // ---- Init WinSock ----
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        DriverLog("Esp32ImuReceiver: WSAStartup failed");
        running_.store(false);
        return;
    }

    SOCKET sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock == INVALID_SOCKET) {
        DriverLog("Esp32ImuReceiver: socket() failed");
        WSACleanup();
        running_.store(false);
        return;
    }

    // Set receive timeout so we can check running_ periodically.
    DWORD timeout_ms = 200;
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO,
               reinterpret_cast<const char*>(&timeout_ms), sizeof(timeout_ms));

    sockaddr_in addr{};
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK); // 127.0.0.1 only
    addr.sin_port        = htons(port_);

    if (bind(sock, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == SOCKET_ERROR) {
        DriverLog("Esp32ImuReceiver: bind() failed on port %u (%d)", port_, WSAGetLastError());
        closesocket(sock);
        WSACleanup();
        running_.store(false);
        return;
    }

    DriverLog("Esp32ImuReceiver: listening on 127.0.0.1:%u (binary quat)", port_);

    Esp32Packet pkt{};
    while (running_.load(std::memory_order_relaxed)) {
        const int recv_len = recv(sock,
            reinterpret_cast<char*>(&pkt), sizeof(pkt), 0);

        if (recv_len == SOCKET_ERROR) {
            const int err = WSAGetLastError();
            if (err == WSAETIMEDOUT || err == WSAEWOULDBLOCK) continue;
            DriverLog("Esp32ImuReceiver: recv error %d", err);
            break;
        }

        if (recv_len != static_cast<int>(sizeof(Esp32Packet))) continue;
        if (pkt.magic != kEsp32Magic)                             continue;

        // Normalize incoming quaternion (ESP32 firmware might not).
        const auto q = NormalizeQuat(pkt.qw, pkt.qx, pkt.qy, pkt.qz);

        // Seqlock write.
        const uint32_t s = state_.seq.load(std::memory_order_relaxed);
        state_.seq.store(s + 1, std::memory_order_release); // → odd
        state_.qw           = q.w;
        state_.qx           = q.x;
        state_.qy           = q.y;
        state_.qz           = q.z;
        state_.timestamp_us = ImuNowUs();
        state_.last_rx_seq  = pkt.seq;
        state_.seq.store(s + 2, std::memory_order_release); // → even
    }

    closesocket(sock);
    WSACleanup();
    DriverLog("Esp32ImuReceiver: thread exited");
}

} // namespace lightvr::tracking
