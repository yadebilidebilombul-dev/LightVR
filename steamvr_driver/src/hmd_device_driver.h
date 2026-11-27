//============ Copyright (c) Valve Corporation, All rights reserved. ============
#pragma once

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#define WIN32_LEAN_AND_MEAN
#define _WINSOCK_DEPRECATED_NO_WARNINGS
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include <windows.h>

// H.264 encoding compile-time flags
// Set to 1 to force H.264 on the driver, 0 to use JPEG only.
#ifndef USE_H264_ENCODING
#define USE_H264_ENCODING 0 // Switched back to JPEG (H264 code kept for reference)
#endif

// NVENC encoding compile-time flag (NVIDIA hardware acceleration)
// Set to 1 to use NVENC instead of FFmpeg for H.264 encoding
// Note: This is controlled by CMake option USE_NVENC_ENCODING
#ifndef USE_NVENC_ENCODING
#define USE_NVENC_ENCODING 1 // Enabled by default when NVENC SDK is available
#endif

#include <atomic>
#include <memory>
#include <string>
#include <thread>
#include <mutex>
#include <queue>
#include <d3d11.h>
#include <wrl/client.h>

#include "openvr_driver.h"
#include "video_generator.h"
#include "transport_manager.h"
#include "transport_channel.h"

#if USE_H264_ENCODING
#include "h264_encoder.h"
#endif

#if USE_NVENC_ENCODING
#include "nvenc_encoder.h"
#endif

struct LightVRDisplayConfig
{
    int32_t window_x = 0;
    int32_t window_y = 0;
    int32_t window_width = 2160;
    int32_t window_height = 2400;
    int32_t render_width = 1512;
    int32_t render_height = 3360;

    // Full resolution for streaming (no crop)
    int32_t stream_width = 1080;
    int32_t stream_height = 2400;
};

class LightVRDisplayComponent : public vr::IVRDisplayComponent
{
public:
    explicit LightVRDisplayComponent(const LightVRDisplayConfig &config);

    bool IsDisplayOnDesktop() override;
    bool IsDisplayRealDisplay() override;
    void GetRecommendedRenderTargetSize(uint32_t *pnWidth, uint32_t *pnHeight) override;
    void GetEyeOutputViewport(vr::EVREye eEye, uint32_t *pnX, uint32_t *pnY, uint32_t *pnWidth, uint32_t *pnHeight) override;
    void GetProjectionRaw(vr::EVREye eEye, float *pfLeft, float *pfRight, float *pfTop, float *pfBottom) override;
    vr::DistortionCoordinates_t ComputeDistortion(vr::EVREye eEye, float fU, float fV) override;
    void GetWindowBounds(int32_t *pnX, int32_t *pnY, uint32_t *pnWidth, uint32_t *pnHeight) override;
    bool ComputeInverseDistortion(vr::HmdVector2_t *pResult, vr::EVREye eEye, uint32_t unChannel, float fU, float fV) override;

private:
    LightVRDisplayConfig config_;
};

// Pipeline performance metrics structure
struct PipelineMetrics {
    std::atomic<uint64_t> steamvr_frames{0};
    std::atomic<uint64_t> texture_capture_frames{0};
    std::atomic<uint64_t> encoding_frames{0};
    std::atomic<uint64_t> transport_frames{0};
    
    std::atomic<uint64_t> texture_capture_total_us{0};
    std::atomic<uint64_t> encoding_total_us{0};
    std::atomic<uint64_t> transport_total_us{0};
    
    std::atomic<uint64_t> texture_capture_max_us{0};
    std::atomic<uint64_t> encoding_max_us{0};
    std::atomic<uint64_t> transport_max_us{0};
    
    std::atomic<uint64_t> last_log_time{0};
    std::atomic<int> log_interval_ms{1000}; // Log every 1 second
    
    void Reset() {
        steamvr_frames.store(0);
        texture_capture_frames.store(0);
        encoding_frames.store(0);
        transport_frames.store(0);
        texture_capture_total_us.store(0);
        encoding_total_us.store(0);
        transport_total_us.store(0);
        texture_capture_max_us.store(0);
        encoding_max_us.store(0);
        transport_max_us.store(0);
    }
    
    void LogMetrics();
};

class LightVRVirtualDisplay : public vr::IVRVirtualDisplay
{
public:
    explicit LightVRVirtualDisplay(const LightVRDisplayConfig &config);
    ~LightVRVirtualDisplay();

    void Present(const vr::PresentInfo_t *pPresentInfo, uint32_t unPresentInfoSize) override;
    void WaitForPresent() override;
    bool GetTimeSinceLastVsync(float *pfSecondsSinceLastVsync, uint64_t *pulFrameCounter) override;

    void ProcessFrameQueue();
    // void AdjustDynamicQuality(int dropped_frames_count); // Commented out - using fixed quality
    
    void SetTransportManager(lightvr::TransportManager* manager);
    void InitializeAsyncEncoder();
    void ShutdownAsyncEncoder();
    void SetShuttingDown();
    void SetStandbyMode(bool standby);
    void ValidateResources();
    
    static PipelineMetrics& GetPipelineMetrics() { return pipeline_metrics_; }

#if USE_H264_ENCODING
    void InitializeH264Encoder(int width, int height);
    void ShutdownH264Encoder();
    void SetUseH264(bool use_h264); // Public method to set codec
#endif

#if USE_NVENC_ENCODING
    bool InitializeNVENCEncoder(int width, int height);
    void ShutdownNVENCEncoder();
    void SetUseNVENC(bool use_nvenc); // Public method to set codec
#endif

private:
    LightVRDisplayConfig config_;
    lightvr::TransportManager* transport_manager_ = nullptr;

    bool CaptureTexture(vr::SharedTextureHandle_t textureHandle, std::vector<uint8_t>& bgr_data, int& width, int& height);

    // Texture capture optimization (cached for performance)
    Microsoft::WRL::ComPtr<ID3D11Device> cached_device_;
    Microsoft::WRL::ComPtr<ID3D11DeviceContext> cached_context_;
    bool device_initialized_ = false;

    // Cached staging texture to avoid allocation every frame
    Microsoft::WRL::ComPtr<ID3D11Texture2D> cached_staging_texture_;
    int cached_width_ = 0;
    int cached_height_ = 0;
    
    // Frame queue for pipeline buffering (replaces single frame flag)
    struct QueuedFrame {
        std::vector<uint8_t> bgr_data;
        int width;
        int height;
        uint64_t frame_id;
    };
    std::queue<QueuedFrame> frame_queue_;
    std::mutex frame_queue_mutex_;
    static const int MAX_FRAME_QUEUE_SIZE = 16; // Increased to handle 90 FPS encoding throughput
    std::atomic<bool> is_processing_queue_{false}; // Prevent queue processing re-entry

    // Async JPEG encoder for non-blocking encoding
    std::unique_ptr<lightvr::AsyncJpegEncoder> async_encoder_;
    std::atomic<uint64_t> frame_counter_{0};
    // std::atomic<int> dynamic_jpeg_quality_{45}; // Dynamic quality adjustment - commented out, using constant
    // static const int JPEG_QUALITY = 80; // Removed - now using GLOBAL_JPEG_QUALITY from video_generator.h
    std::atomic<bool> is_shutting_down_{false}; // Prevent callbacks after destruction
    std::atomic<bool> is_standby_mode_{false}; // Standby mode flag
    
    // Static pipeline metrics (shared across all instances)
    static PipelineMetrics pipeline_metrics_;

#if USE_H264_ENCODING
    // H.264 encoder for alternative codec (FFmpeg - deprecated)
    std::unique_ptr<lightvr::H264Encoder> h264_encoder_;
    std::atomic<bool> use_h264_{false}; // JPEG is the default (H264 code kept for reference)
    bool GetUseH264() const { return use_h264_.load(); }
#endif

#if USE_NVENC_ENCODING
    // NVENC encoder for hardware-accelerated H.264 encoding
    std::unique_ptr<lightvr::NVENCEncoder> nvenc_encoder_;
    std::atomic<bool> use_nvenc_{false}; // JPEG is the default
    bool GetUseNVENC() const { return use_nvenc_.load(); }
#endif
};


class LightVRHmdDriver : public vr::ITrackedDeviceServerDriver
{
public:
    LightVRHmdDriver();
    vr::EVRInitError Activate(uint32_t unObjectId) override;
    void EnterStandby() override;
    void LeaveStandby(); // Custom method for standby exit handling
    void *GetComponent(const char *pchComponentNameAndVersion) override;
    void DebugRequest(const char *pchRequest, char *pchResponseBuffer, uint32_t unResponseBufferSize) override;
    vr::DriverPose_t GetPose() override;
    void Deactivate() override;

    const std::string &GetSerialNumber();
    void RunFrame();
    void ProcessEvent(const vr::VREvent_t &vrevent);
    void PoseUpdateThread();
    LightVRVirtualDisplay* GetVirtualDisplay();
    void SetSelectedCodec(uint8_t codec_type); // 0 = JPEG, 1 = H.264 (FFmpeg or NVENC)

private:
    std::unique_ptr<LightVRDisplayComponent> display_component_;
    std::unique_ptr<LightVRVirtualDisplay> virtual_display_;

    std::string model_number_;
    std::string serial_number_;
    std::atomic<int> frame_number_{0};
    std::atomic<bool> is_active_{false};
    std::atomic<uint32_t> device_index_{vr::k_unTrackedDeviceIndexInvalid};
    std::thread pose_thread_;
    
    // New transport manager (replaces LightVRBridgeClient)
    std::unique_ptr<lightvr::TransportManager> transport_manager_;

    // HTTP API for runtime IPD changes
    std::thread http_thread_;
    std::atomic<bool> http_running_{false};
    void StartHttpServer();
    void StopHttpServer();
    // Apply IPD and notify Steam properties
    void ApplyUserIpd(float ipd);

    // UDP server for receiving XYZ coordinates from camFind.py
    std::thread udp_server_thread_;
    std::atomic<bool> udp_server_running_{false};
    void StartUdpServer();
    void StopUdpServer();
    
    // Latest XYZ coordinates from UDP (thread-safe access)
    struct UdpPosition {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
        bool valid = false;
        std::chrono::steady_clock::time_point timestamp;
    };
    UdpPosition udp_position_;
    std::mutex udp_position_mutex_;
    
    // Latest sensor data from TransportManager (thread-safe access)
    lightvr::SensorSample latest_sensor_;
    lightvr::FrameSettings latest_frame_settings_;
    std::mutex sensor_data_mutex_;
};
