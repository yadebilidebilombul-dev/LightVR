#pragma once

#include "config/driver_config.h"
#include "d3d11_capture.h"
#include "video_encoder.h"

#include <atomic>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>

namespace lightvr::video {

// Manages zero-CPU D3D11 capture, asynchronous hardware/fallback encoding, and dynamic resize/bitrate.
class VideoPipeline {
public:
    using FrameCallback = std::function<void(EncodedPacket&&)>;

    explicit VideoPipeline(const DriverConfig& config);
    ~VideoPipeline();

    bool Start(FrameCallback callback);
    void Stop();

    // Fast path called from SteamVR IVRVirtualDisplay::Present() (~0.2ms GPU copy + wake).
    void SubmitSharedTexture(HANDLE sharedHandle, uint64_t ptsUs);

    void ConfigureStream(
        uint32_t streamWidth,
        uint32_t streamHeight,
        uint32_t fps,
        uint32_t bitrateKbps,
        uint8_t clientCodecMask);

    void RequestIdr();

    protocol::VideoCodec ActiveCodec() const;
    bool IsH264HardwareReady() const { return h264Supported_.load(); }
    uint32_t StreamWidth() const { return streamWidth_.load(); }
    uint32_t StreamHeight() const { return streamHeight_.load(); }

private:
    void EncodeLoop();
    bool EnsureEncoderInitialized();
    std::unique_ptr<IVideoEncoder> CreateBestEncoder(bool allowH264);

    DriverConfig config_;
    D3D11Capture capture_;
    FrameCallback onEncoded_;

    std::atomic<bool> running_{false};
    std::atomic<bool> forceIdr_{true};
    std::atomic<bool> reinitRequested_{false};
    std::atomic<bool> bitrateDirty_{false};
    std::atomic<bool> h264Supported_{false};

    std::atomic<uint32_t> streamWidth_{1920};
    std::atomic<uint32_t> streamHeight_{1080};
    std::atomic<uint32_t> fps_{90};
    std::atomic<uint32_t> bitrateKbps_{30000};
    std::atomic<uint8_t> clientCodecMask_{protocol::kCodecMaskH264 | protocol::kCodecMaskJpeg};
    std::atomic<protocol::VideoCodec> activeCodec_{protocol::VideoCodec::Unknown};

    std::mutex wakeMutex_;
    std::condition_variable wakeCv_;
    bool hasPendingFrame_ = false;
    uint64_t pendingPtsUs_ = 0;

    std::thread encodeThread_;
    std::unique_ptr<IVideoEncoder> encoder_;
};

} // namespace lightvr::video
