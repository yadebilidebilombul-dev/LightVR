#pragma once

#include <string>
#include <cstdint>
#include <vector>
#include <memory>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <queue>
#include <atomic>
#include <functional>
#include <iostream>

// Include windows.h for ULONG_PTR and GDI+ types
#include <windows.h>

namespace lightvr {

// Global JPEG quality setting (used across all encoders)
static const int GLOBAL_JPEG_QUALITY = 45;

struct IMUData {
    float acc[3];
    float gyro[3];
    float mag[3];
    float rot[4];
};

// Frame data for async encoding
struct AsyncFrameData {
    std::vector<uint8_t> bgr_data;
    int width;
    int height;
    uint64_t frame_id;
};

class VideoGenerator {
public:
    VideoGenerator();
    ~VideoGenerator();

    // Generate test eye image with overlay data
    // Returns base64 encoded JPEG
    std::string GenerateTestEye(
        const char* name,
        float scale,
        int eye_offset,
        const IMUData& imu
    );

    // Helper to encode image to JPEG base64
    std::string EncodeJpegBase64(uint8_t* bgr_data, int width, int height);

    // Helper to encode image to JPEG binary (no base64)
    std::vector<uint8_t> EncodeJpegBinary(uint8_t* bgr_data, int width, int height);
    
    // Set JPEG quality for encoding (1-100, lower = faster but lower quality)
    void SetJpegQuality(int quality) { jpeg_quality_ = quality; }
    int GetJpegQuality() const { return jpeg_quality_; }

    // Global cleanup for GDI+ resources (call when shutting down)
    static void ShutdownGDIPlus();

    // Check if GDI+ is initialized
    static bool IsGDIPlusInitialized() { return gdiplus_initialized_; }
    
    // Check GDI+ health and reinitialize if needed
    static bool CheckGDIPlusHealth();

private:
    static const int EYE_WIDTH = 160;
    static const int EYE_HEIGHT = 120;
    static const int DEFAULT_JPEG_QUALITY = GLOBAL_JPEG_QUALITY; // Use global quality setting
    
    float scale_left;
    float scale_right;
    int ipd;
    IMUData imu;
    int jpeg_quality_ = DEFAULT_JPEG_QUALITY;
    
    // GDI+ resource pooling
    static bool gdiplus_initialized_;
    static ULONG_PTR gdiplus_token_;
    static std::mutex gdiplus_init_mutex_;
    static int gdiplus_init_retry_count_;
};

// Async JPEG encoder with queue
class AsyncJpegEncoder {
public:
    using EncodeCallback = std::function<void(const std::vector<uint8_t>&, uint64_t)>;
    
    AsyncJpegEncoder();
    ~AsyncJpegEncoder();
    
    // Start the encoder thread
    void Start();
    
    // Stop the encoder thread
    void Stop();
    
    // Queue a frame for encoding
    void EncodeFrame(AsyncFrameData frame, EncodeCallback callback);
    
    // Set JPEG quality
    void SetQuality(int quality) { quality_ = quality; }
    
private:
    void EncoderThread();
    std::vector<uint8_t> EncodeJpeg(const AsyncFrameData& frame);
    
    std::thread encoder_thread_;
    std::atomic<bool> running_{false};
    std::atomic<int> quality_{GLOBAL_JPEG_QUALITY}; // Use global quality setting
    
    // Frame queue
    struct QueuedFrame {
        AsyncFrameData data;
        EncodeCallback callback;
    };
    std::queue<QueuedFrame> frame_queue_;
    std::mutex queue_mutex_;
    std::condition_variable queue_cv_;
    static const int MAX_FRAME_QUEUE_SIZE = 16; // Increased to match virtual display queue size
    
    // GDI+ initialization for encoder thread
    static bool encoder_gdiplus_initialized_;
    static ULONG_PTR encoder_gdiplus_token_;
    static int encoder_gdiplus_init_retry_count_;
};

} // namespace lightvr
