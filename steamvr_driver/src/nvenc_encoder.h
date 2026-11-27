#pragma once

#include <string>
#include <vector>
#include <memory>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <queue>
#include <atomic>
#include <functional>
#include <cstdint>

// Forward declarations for NVENC types (will be replaced with actual SDK headers)
#ifdef USE_NVENC_ENCODING
// Try to include NVENC SDK headers - these may not be available if SDK is not installed
#pragma warning(push)
#pragma warning(disable : 4005) // Disable macro redefinition warnings
#include "NvEncoder.h"
#include "NvEncoderCuda.h"
#include <cuda.h>
#include <cuda_runtime.h>
#pragma warning(pop)
#endif

namespace lightvr {

// Frame data for NVENC encoding
struct NVENCFrameData {
    std::vector<uint8_t> bgr_data;
    int width;
    int height;
    uint64_t frame_id;
};

class NVENCEncoder {
public:
    using EncodeCallback = std::function<void(const std::vector<uint8_t>&, uint64_t)>;
    
    NVENCEncoder();
    ~NVENCEncoder();
    
    // Start the encoder with specified dimensions
    bool Start(int width, int height);
    
    // Stop the encoder
    void Stop();
    
    // Queue a frame for encoding
    void EncodeFrame(NVENCFrameData frame, EncodeCallback callback);
    
    // Check if encoder is running
    bool IsRunning() const { return running_.load(); }
    
    // Check if NVENC is available on this system
    static bool IsNVENCAvailable();
    
    // Get last error message
    std::string GetLastError() const { return last_error_; }

private:
    void EncoderThread();
    bool InitializeNVENC();
    void ShutdownNVENC();
    std::vector<uint8_t> EncodeFrameInternal(const NVENCFrameData& frame);
    
    std::thread encoder_thread_;
    std::atomic<bool> running_{false};
    std::atomic<bool> nvenc_ready_{false};
    
    int width_ = 0;
    int height_ = 0;
    std::string last_error_;
    std::vector<uint8_t> sequence_params_;
    std::atomic<uint64_t> frame_counter_{0};
    
    // Frame queue
    struct QueuedFrame {
        NVENCFrameData data;
        EncodeCallback callback;
    };
    std::queue<QueuedFrame> frame_queue_;
    std::mutex queue_mutex_;
    std::condition_variable queue_cv_;
    
    static const int MAX_FRAME_QUEUE_SIZE = 16; // Match virtual display queue size
    
#ifdef USE_NVENC_ENCODING
    // NVENC-specific members
    CUcontext cu_context_ = nullptr;
    CUdevice cu_device_ = 0;
    std::unique_ptr<NvEncoderCuda> encoder_;
    NV_ENC_BUFFER_FORMAT buffer_format_;
#endif
};

} // namespace lightvr
