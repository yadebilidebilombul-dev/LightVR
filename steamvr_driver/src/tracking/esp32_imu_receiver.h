#pragma once
// ============================================================
// Esp32ImuReceiver — non-blocking UDP receiver for the binary
// quaternion stream from the ESP32 controller firmware.
//
// Runs a background thread that reads datagrams as they arrive.
// The main pose loop calls GetRotation() — zero-copy, lock-free.
//
// If no packet has arrived yet (or last packet is stale),
// returns identity quaternion so the controller still has
// a valid 3DOF position with undefined rotation.
// ============================================================

#include "esp32_protocol.h"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <thread>

// WinSock — included here so callers don't have to order headers.
#ifndef WIN32_LEAN_AND_MEAN
#  define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>

namespace lightvr::tracking {

struct Quaternion {
    float w = 1.f, x = 0.f, y = 0.f, z = 0.f;
};

class Esp32ImuReceiver {
public:
    // port: UDP port to listen on (default kEsp32DefaultPort = 8890)
    // staleness_ms: if no packet within this window, return identity
    explicit Esp32ImuReceiver(uint16_t port       = kEsp32DefaultPort,
                              uint32_t staleness_ms = 500u)
        : port_(port), staleness_ms_(staleness_ms) {}

    ~Esp32ImuReceiver() { Stop(); }

    // Start background listener thread. Safe to call multiple times.
    void Start();
    void Stop();

    bool IsRunning() const { return running_.load(std::memory_order_relaxed); }

    // Returns the latest valid quaternion, or identity if stale / not connected.
    // Thread-safe, lock-free.
    Quaternion GetRotation() const;

    // True if a packet was received within staleness_ms.
    bool IsConnected() const;

private:
    void ListenerThread();

    uint16_t port_;
    uint32_t staleness_ms_;

    std::atomic<bool> running_{false};
    std::thread thread_;

    // Shared state written by ListenerThread, read by GetRotation().
    // Protected with a simple seqlock (same pattern as BallShmFrame).
    struct alignas(64) ImuState {
        std::atomic<uint32_t> seq{0};
        float    qw = 1.f, qx = 0.f, qy = 0.f, qz = 0.f;
        uint64_t timestamp_us = 0u;
        uint32_t last_rx_seq  = 0u; // last ESP32 seq number received
    };
    ImuState state_;
};

} // namespace lightvr::tracking
