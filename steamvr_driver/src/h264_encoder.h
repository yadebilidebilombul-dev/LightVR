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

namespace lightvr {

// Frame data for H.264 encoding
struct H264FrameData {
    std::vector<uint8_t> bgr_data;
    int width;
    int height;
    uint64_t frame_id;
};

class H264Encoder {
public:
    using EncodeCallback = std::function<void(const std::vector<uint8_t>&, uint64_t)>;
    
    H264Encoder();
    ~H264Encoder();
    
    // Start the encoder with specified dimensions
    bool Start(int width, int height);
    
    // Stop the encoder
    void Stop();
    
    // Queue a frame for encoding
    void EncodeFrame(H264FrameData frame, EncodeCallback callback);
    
    // Check if encoder is running
    bool IsRunning() const { return running_.load(); }
    
    // Get last error message
    std::string GetLastError() const { return last_error_; }

private:
    void EncoderThread();
    void OutputReaderThread();
    bool FindFFmpegPath();
    bool StartFFmpegProcess();
    void StopFFmpegProcess();
    std::vector<uint8_t> ReadH264Data();
    
    std::thread encoder_thread_;
    std::thread output_reader_thread_;
    std::atomic<bool> running_{false};
    std::atomic<bool> ffmpeg_ready_{false};
    
    int width_ = 0;
    int height_ = 0;
    std::string ffmpeg_path_;
    std::string last_error_;
    
    // Frame queue
    struct QueuedFrame {
        H264FrameData data;
        EncodeCallback callback;
    };
    std::queue<QueuedFrame> frame_queue_;
    std::mutex queue_mutex_;
    std::condition_variable queue_cv_;

    std::queue<std::vector<uint8_t>> output_queue_;
    std::mutex output_mutex_;
    std::condition_variable output_cv_;
    
    // Process handles
#ifdef _WIN32
    void* ffmpeg_process_ = nullptr;
    void* stdin_write_ = nullptr;
    void* stdout_read_ = nullptr;
#else
    int ffmpeg_process_ = -1;
    int stdin_write_ = -1;
    int stdout_read_ = -1;
#endif
    
    static const int MAX_FRAME_QUEUE_SIZE = 1; // Ultra-low latency for VR
    static const int READ_BUFFER_SIZE = 65536;
};

} // namespace lightvr