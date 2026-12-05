#pragma once
// ============================================================
// LightVR — shared ball-tracking IPC protocol
//
// Used by OpticalMoves (writer) and driver_lightvr (reader).
// Copy this header to both projects; do NOT link them together.
//
// Transport: Windows Named Shared Memory  (zero-copy, < 1 µs)
// Sync:      seqlock  (writer increments seq before/after write;
//            odd seq = write in progress, even = data stable)
// ============================================================

#ifdef _WIN32
#  ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#  endif
#  include <windows.h>
#endif

#include <atomic>
#include <cstdint>

namespace lightvr {

// SHM object name — must match in both processes.
static constexpr wchar_t kBallShmName[]    = L"Local\\LightVR_BallTrack_v1";
static constexpr wchar_t kBall2ShmName[]   = L"Local\\LightVR_BallTrack2_v1";
static constexpr uint32_t kBallShmMagic   = 0x4C425431u; // "LBT1"
static constexpr uint32_t kBallShmVersion = 1u;

// Size of each field is intentional (plain float, not double)
// to keep the struct cache-line friendly and simple.

#pragma pack(push, 1)
struct BallShmFrame {
    // ---- identity / health -------------------------------------------
    uint32_t magic;      // == kBallShmMagic; zero until first write
    uint32_t version;    // == kBallShmVersion

    // ---- seqlock counter ---------------------------------------------
    // Writer: seq++ (→ odd) → write payload → seq++ (→ even)
    // Reader: read seq, copy payload, read seq again; retry if odd or changed.
    std::atomic<uint32_t> seq;

    // ---- payload (written under seqlock) -----------------------------
    uint64_t timestamp_us;   // monotonic wall time (µs); from QueryPerformanceCounter

    // Position in OpenVR world coordinates (metres):
    //   OpticalMoves camera-space → OpenVR:  x→x,  y→−y,  z→−z
    //   Caller is responsible for camera-to-world offset calibration.
    float x_m;
    float y_m;
    float z_m;

    float radius_px;      // detected ball radius in pixels (debug / size hint)
    float confidence;     // circularity score 0..1 (1 = perfect circle)

    uint8_t found;        // 1 if ball detected on this frame, 0 otherwise
    uint8_t _pad[3];
};
#pragma pack(pop)

static constexpr SIZE_T kBallShmSize = sizeof(BallShmFrame);

static_assert(sizeof(BallShmFrame) <= 64, "BallShmFrame should fit in one cache line");

} // namespace lightvr
