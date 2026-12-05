#pragma once
// ============================================================
// BallShmWriter — OpticalMoves-side writer helper (header-only)
//
// Drop this file into the OpticalMoves project alongside
// lightvr_ball_shm.h and include it in main.cpp.
//
// Usage:
//   lightvr::BallShmWriter writer;
//   writer.Open();             // call once at startup
//
//   // in the per-frame loop, after estimateBallDistance():
//   if (ball.found && ball.has_distance) {
//       writer.Write(ball.x_mm * 0.001f,
//                    ball.y_mm * 0.001f,
//                    ball.z_mm * 0.001f,
//                    ball.radius_px,
//                    (float)ball.circularity);
//   } else {
//       writer.WriteLost();
//   }
//
//   writer.Close();            // call at shutdown
// ============================================================

#include "lightvr_ball_shm.h"

#include <cstdint>
#include <cstring>

#ifdef _WIN32
#  ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#  endif
#  include <windows.h>
#endif

namespace lightvr {

class BallShmWriter {
public:
    BallShmWriter() = default;
    ~BallShmWriter() { Close(); }

    bool Open(const wchar_t* shm_name = kBallShmName) {
        if (shm_) return true;

        hMap_ = CreateFileMappingW(
            INVALID_HANDLE_VALUE, nullptr,
            PAGE_READWRITE, 0, (DWORD)kBallShmSize,
            shm_name);

        if (!hMap_) return false;

        shm_ = static_cast<BallShmFrame*>(
            MapViewOfFile(hMap_, FILE_MAP_WRITE, 0, 0, kBallShmSize));

        if (!shm_) {
            CloseHandle(hMap_);
            hMap_ = nullptr;
            return false;
        }

        // Zero-init and write identity fields.
        std::memset(shm_, 0, kBallShmSize);
        shm_->magic   = kBallShmMagic;
        shm_->version = kBallShmVersion;
        shm_->seq.store(0, std::memory_order_relaxed);
        return true;
    }

    // Write a valid ball detection.
    // x_m, y_m, z_m — already converted to OpenVR space (metres):
    //   x_m =  ball.x_mm * 0.001f
    //   y_m = -ball.y_mm * 0.001f   (camera Y-down → OpenVR Y-up)
    //   z_m = -ball.z_mm * 0.001f   (camera +Z fwd → OpenVR -Z fwd)
    void Write(float x_m, float y_m, float z_m,
               float radius_px, float confidence)
    {
        if (!shm_) return;
        const uint32_t s = shm_->seq.load(std::memory_order_relaxed);
        shm_->seq.store(s + 1, std::memory_order_release); // → odd (writing)
        shm_->timestamp_us = NowUs();
        shm_->x_m          = x_m;
        shm_->y_m          = y_m;
        shm_->z_m          = z_m;
        shm_->radius_px    = radius_px;
        shm_->confidence   = confidence;
        shm_->found        = 1;
        shm_->seq.store(s + 2, std::memory_order_release); // → even (ready)
    }

    // Signal that ball is not visible this frame.
    void WriteLost() {
        if (!shm_) return;
        shm_->found = 0; // single-byte — no seqlock needed
    }

    void Close() {
        if (shm_) { UnmapViewOfFile(shm_); shm_ = nullptr; }
        if (hMap_) { CloseHandle(hMap_); hMap_ = nullptr; }
    }

    bool IsOpen() const { return shm_ != nullptr; }

private:
    static uint64_t NowUs() {
        LARGE_INTEGER freq, now;
        QueryPerformanceFrequency(&freq);
        QueryPerformanceCounter(&now);
        return static_cast<uint64_t>(now.QuadPart * 1'000'000ULL / freq.QuadPart);
    }

    HANDLE        hMap_ = nullptr;
    BallShmFrame* shm_  = nullptr;
};

} // namespace lightvr
