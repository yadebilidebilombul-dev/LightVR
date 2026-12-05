#pragma once
// ============================================================
// LightVR — shared HMD pose IPC protocol
//
// Written by driver_lightvr.dll (PoseLoop, ~250 Hz).
// Read by OpticalMoves debug_top_view.h (read-only).
//
// Same seqlock pattern as lightvr_ball_shm.h.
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

static constexpr wchar_t  kHmdShmName[]    = L"Local\\LightVR_HmdPose_v1";
static constexpr uint32_t kHmdShmMagic     = 0x4C485031u; // "LHP1"
static constexpr uint32_t kHmdShmVersion   = 1u;

#pragma pack(push, 1)
struct HmdShmFrame {
    uint32_t magic;
    uint32_t version;
    std::atomic<uint32_t> seq; // seqlock: odd=writing, even=stable

    uint64_t timestamp_us;

    // Position in OpenVR world/driver space (metres)
    float px, py, pz;

    // Orientation quaternion (OpenVR convention: w first)
    float qw, qx, qy, qz;

    uint8_t  connected; // 1 = HMD active
    uint8_t  _pad[3];
};
#pragma pack(pop)

static constexpr SIZE_T kHmdShmSize = sizeof(HmdShmFrame);
static_assert(sizeof(HmdShmFrame) <= 64, "HmdShmFrame should fit in one cache line");

} // namespace lightvr
