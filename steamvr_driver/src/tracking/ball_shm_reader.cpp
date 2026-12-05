#include "ball_shm_reader.h"
#include "../driverlog.h"

#include <cstring>

namespace lightvr::tracking {

// ---- helpers -------------------------------------------------------

static uint64_t NowUs() {
    LARGE_INTEGER freq, now;
    QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&now);
    return static_cast<uint64_t>(now.QuadPart * 1'000'000ULL / freq.QuadPart);
}

// ---- BallShmReader -------------------------------------------------

bool BallShmReader::Open() {
    if (shm_) return true; // already open

    hMap_ = OpenFileMappingW(FILE_MAP_READ, FALSE, lightvr::kBallShmName);
    if (!hMap_) {
        // OpticalMoves not yet running — silent, TryRead will retry.
        return false;
    }

    shm_ = static_cast<const lightvr::BallShmFrame*>(
        MapViewOfFile(hMap_, FILE_MAP_READ, 0, 0, lightvr::kBallShmSize));

    if (!shm_) {
        CloseHandle(hMap_);
        hMap_ = nullptr;
        DriverLog("BallShmReader: MapViewOfFile failed (%lu)", GetLastError());
        return false;
    }

    if (shm_->magic != lightvr::kBallShmMagic || shm_->version != lightvr::kBallShmVersion) {
        // Memory exists but hasn't been initialised by the writer yet.
        // Will become valid on next TryRead call.
    }

    DriverLog("BallShmReader: opened shared memory '%ls'", lightvr::kBallShmName);
    return true;
}

BallPose BallShmReader::TryRead(uint32_t staleness_ms) {
    // Lazy open: keep trying until OpticalMoves appears.
    if (!shm_) {
        Open();
        if (!shm_) return last_pose_; // not found, return stale/zero
    }

    // Seqlock read: retry if writer is mid-write (odd seq) or seq changed.
    for (int attempts = 0; attempts < 4; ++attempts) {
        const uint32_t seq1 = shm_->seq.load(std::memory_order_acquire);
        if (seq1 & 1u) continue; // writer active — spin

        const uint8_t  found     = shm_->found;
        const float    x         = shm_->x_m;
        const float    y         = shm_->y_m;
        const float    z         = shm_->z_m;
        const float    conf      = shm_->confidence;
        const uint64_t ts        = shm_->timestamp_us;

        const uint32_t seq2 = shm_->seq.load(std::memory_order_acquire);
        if (seq1 != seq2) continue; // torn read — retry

        // Data is consistent.
        if (found) {
            last_valid_ts_us_ = ts;
            last_pose_ = { x, y, z, conf, true };
        } else {
            last_pose_.found = false;
        }

        // Staleness check regardless of found flag.
        const uint64_t now_us   = NowUs();
        const uint64_t age_ms   = (now_us - last_valid_ts_us_) / 1000u;
        if (last_valid_ts_us_ == 0 || age_ms > staleness_ms) {
            last_pose_.found = false;
        }

        return last_pose_;
    }

    // All retries failed (very busy writer) — return last known.
    return last_pose_;
}

void BallShmReader::Close() {
    if (shm_) {
        UnmapViewOfFile(shm_);
        shm_ = nullptr;
    }
    if (hMap_) {
        CloseHandle(hMap_);
        hMap_ = nullptr;
    }
}

} // namespace lightvr::tracking
