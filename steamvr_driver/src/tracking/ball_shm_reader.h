#pragma once
// ============================================================
// BallShmReader — driver-side consumer of LightVR shared memory.
//
// Call Open() once at controller Activate().
// Call TryRead() every pose loop — it is lock-free and cheap.
// ============================================================

#include "lightvr_ball_shm.h"
#include <chrono>
#include <cstdint>

namespace lightvr::tracking {

struct BallPose {
    float x_m = 0.f;
    float y_m = 0.f;
    float z_m = 0.f;
    float confidence = 0.f;
    bool  found      = false;
};

class BallShmReader {
public:
    // Returns true if the shared memory was opened successfully.
    // The writer (OpticalMoves) must already be running; if not,
    // TryRead() will simply return found=false until it appears.
    bool Open();

    // Attempts to open if not yet open (retried each call until success).
    // Returns the latest stable ball pose.
    // staleness_ms: if the last valid frame is older than this, found=false.
    BallPose TryRead(uint32_t staleness_ms = 150u);

    void Close();
    bool IsOpen() const { return shm_ != nullptr; }

private:
    HANDLE hMap_  = nullptr;
    const lightvr::BallShmFrame* shm_ = nullptr;

    uint64_t last_valid_ts_us_ = 0u;
    BallPose last_pose_;
};

} // namespace lightvr::tracking
