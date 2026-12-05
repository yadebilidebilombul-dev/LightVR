#pragma once
// ============================================================
// HmdShmWriter — header-only, used only inside driver_lightvr.
// Writes the current HMD pose to Named Shared Memory so that
// external tools (debug_top_view, etc.) can read it.
// ============================================================

#include "lightvr_hmd_shm.h"
#include <cstring>

namespace lightvr {

class HmdShmWriter {
public:
    HmdShmWriter() = default;
    ~HmdShmWriter() { Close(); }

    bool Open() {
        if (shm_) return true;
        hMap_ = CreateFileMappingW(INVALID_HANDLE_VALUE, nullptr,
            PAGE_READWRITE, 0, (DWORD)kHmdShmSize, kHmdShmName);
        if (!hMap_) return false;
        shm_ = static_cast<HmdShmFrame*>(
            MapViewOfFile(hMap_, FILE_MAP_WRITE, 0, 0, kHmdShmSize));
        if (!shm_) { CloseHandle(hMap_); hMap_ = nullptr; return false; }
        std::memset(shm_, 0, kHmdShmSize);
        shm_->magic   = kHmdShmMagic;
        shm_->version = kHmdShmVersion;
        shm_->seq.store(0, std::memory_order_relaxed);
        return true;
    }

    void Write(float px, float py, float pz,
               float qw, float qx, float qy, float qz) {
        if (!shm_) return;
        const uint32_t s = shm_->seq.load(std::memory_order_relaxed);
        shm_->seq.store(s + 1, std::memory_order_release);
        shm_->timestamp_us = NowUs();
        shm_->px = px; shm_->py = py; shm_->pz = pz;
        shm_->qw = qw; shm_->qx = qx; shm_->qy = qy; shm_->qz = qz;
        shm_->connected = 1;
        shm_->seq.store(s + 2, std::memory_order_release);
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
    HmdShmFrame*  shm_  = nullptr;
};

} // namespace lightvr
