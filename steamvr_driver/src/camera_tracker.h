//============ Copyright (c) Valve Corporation, All rights reserved. ============
#pragma once

#include <string>
#include <vector>
#include <thread>
#include <mutex>
#include <chrono>
#include <atomic>

namespace lightvr {

struct CameraTrackerConfig
{
    int camera_id = 0;
    int capture_width = 1920;
    int capture_height = 1080;
    int blur_radius = 15;
    double thresh_coeff = 0.85;
    double known_diameter_mm = 100.0;
    double reference_distance_mm = 1000.0;
    double reference_radius_px = 160.0;
    double movement_scale = 0.5; // Scale coefficient for movement (0.5 = half, 2.0 = double)
};

struct TrackingResult
{
    float x = 0.0f;  // X coordinate in meters
    float y = 0.0f;  // Y coordinate in meters
    float z = 0.0f;  // Z coordinate in meters (depth)
    bool valid = false;
    int center_x = 0;  // Center X in pixels
    int center_y = 0;  // Center Y in pixels
    int radius = 0;    // Radius in pixels
};

class CameraTracker
{
public:
    CameraTracker();
    ~CameraTracker();

    bool Initialize(const CameraTrackerConfig& config);
    void Shutdown();
    
    TrackingResult GetLatestPosition();
    bool LoadConfigFromFile(const std::string& config_path);

private:
    void CaptureThread();
    bool FindBrightObject(const unsigned char* frame_data, int width, int height, 
                          int& center_x, int& center_y, int& radius);
    void ApplyGaussianBlur(const unsigned char* input, unsigned char* output, 
                          int width, int height, int radius);
    double CalculateFocalConstant() const;
    bool ConvertNV12ToRGB24(const unsigned char* nv12_data, int width, int height, 
                            std::vector<unsigned char>& rgb24_data);

    CameraTrackerConfig config_;
    std::atomic<bool> running_{false};
    std::thread capture_thread_;
    std::thread debug_server_thread_;
    
    TrackingResult latest_result_;
    std::mutex result_mutex_;
    
    // Previous position for relative movement calculation
    float prev_x_ = 0.0f;
    float prev_y_ = 0.0f;
    float prev_z_ = 0.0f;
    bool has_prev_position_ = false;
    std::mutex position_mutex_;
    
    std::vector<unsigned char> latest_frame_; // Latest RGB24 frame with overlay
    std::mutex frame_mutex_;

    // Actual frame dimensions of the latest decoded frame. These may differ
    // from config_.capture_width/height if the camera or MJPEG frames use a
    // different resolution. Protected by frame_mutex_ when accessed/updated.
    int frame_width_ = 0;
    int frame_height_ = 0;
    
    void* camera_handle_ = nullptr;
    double focal_const_ = 0.0;
    std::chrono::steady_clock::time_point last_log_time_;
    
    void DebugServerThread();
    void EncodeJPEG(const std::vector<unsigned char>& rgb_data, int width, int height, 
                    std::vector<unsigned char>& jpeg_data);
};

} // namespace lightvr
