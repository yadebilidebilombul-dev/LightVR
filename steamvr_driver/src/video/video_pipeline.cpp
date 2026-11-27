#include "video_pipeline.h"
#include "nvenc_d3d11_encoder.h"
#include "mf_h264_encoder.h"
#include "jpeg_encoder.h"
#include "driverlog.h"

#include <chrono>

namespace lightvr::video {

VideoPipeline::VideoPipeline(const DriverConfig& config)
    : config_(config) {
    streamWidth_.store(config_.windowWidth);
    streamHeight_.store(config_.windowHeight);
    fps_.store(config_.targetFps);
    bitrateKbps_.store(config_.wifiBitrateKbps);
    h264Supported_.store(NvencD3D11Encoder::IsAvailable());
}

VideoPipeline::~VideoPipeline() {
    Stop();
}

bool VideoPipeline::Start(FrameCallback callback) {
    if (running_.load()) return true;
    onEncoded_ = std::move(callback);

    if (!capture_.Initialize()) {
        DriverLog("VideoPipeline: D3D11Capture initialization failed");
        return false;
    }

    reinitRequested_.store(true);
    forceIdr_.store(true);
    running_.store(true);
    encodeThread_ = std::thread(&VideoPipeline::EncodeLoop, this);
    return true;
}

void VideoPipeline::Stop() {
    if (!running_.exchange(false)) return;
    {
        std::lock_guard<std::mutex> lock(wakeMutex_);
        wakeCv_.notify_all();
    }
    if (encodeThread_.joinable()) {
        encodeThread_.join();
    }
    if (encoder_) {
        encoder_->Shutdown();
        encoder_.reset();
    }
    capture_.Shutdown();
    activeCodec_.store(protocol::VideoCodec::Unknown);
}

void VideoPipeline::SubmitSharedTexture(HANDLE sharedHandle, uint64_t ptsUs) {
    if (!running_.load() || !sharedHandle) return;
    uint32_t w = 0, h = 0;
    if (!capture_.CaptureSharedTexture(sharedHandle, w, h)) {
        return;
    }

    {
        std::lock_guard<std::mutex> lock(wakeMutex_);
        pendingPtsUs_ = ptsUs;
        hasPendingFrame_ = true;
    }
    wakeCv_.notify_one();
}

void VideoPipeline::ConfigureStream(
    uint32_t streamWidth,
    uint32_t streamHeight,
    uint32_t fps,
    uint32_t bitrateKbps,
    uint8_t clientCodecMask) {
    const uint32_t oldW = streamWidth_.exchange(streamWidth);
    const uint32_t oldH = streamHeight_.exchange(streamHeight);
    const uint32_t oldFps = fps_.exchange(fps);
    const uint8_t oldMask = clientCodecMask_.exchange(clientCodecMask);
    const uint32_t oldBitrate = bitrateKbps_.exchange(bitrateKbps);

    if (oldW != streamWidth || oldH != streamHeight || oldFps != fps || oldMask != clientCodecMask) {
        reinitRequested_.store(true);
        forceIdr_.store(true);
    } else if (oldBitrate != bitrateKbps) {
        bitrateDirty_.store(true);
    }
    wakeCv_.notify_one();
}

void VideoPipeline::RequestIdr() {
    forceIdr_.store(true);
}

protocol::VideoCodec VideoPipeline::ActiveCodec() const {
    return activeCodec_.load();
}

std::unique_ptr<IVideoEncoder> VideoPipeline::CreateBestEncoder(bool allowH264) {
    const uint32_t w = streamWidth_.load();
    const uint32_t h = streamHeight_.load();
    const uint32_t fps = fps_.load();
    const uint32_t kbps = bitrateKbps_.load();

    if (allowH264 && config_.preferCodec != CodecPreference::Jpeg) {
        auto nv = std::make_unique<NvencD3D11Encoder>();
        if (nv->Initialize(capture_.Device(), capture_.Context(), capture_.ContextMutex(), w, h, fps, kbps)) {
            h264Supported_.store(true);
            return nv;
        }
        auto mf = std::make_unique<MfH264Encoder>();
        if (mf->Initialize(capture_.Device(), capture_.Context(), capture_.ContextMutex(), w, h, fps, kbps)) {
            h264Supported_.store(true);
            return mf;
        }
        h264Supported_.store(false);
    }

    auto jpg = std::make_unique<JpegEncoder>(config_.jpegQuality);
    if (jpg->Initialize(capture_.Device(), capture_.Context(), capture_.ContextMutex(), w, h, fps, kbps)) {
        return jpg;
    }
    return nullptr;
}

bool VideoPipeline::EnsureEncoderInitialized() {
    if (reinitRequested_.exchange(false) || !encoder_ || !encoder_->IsInitialized()) {
        if (encoder_) {
            encoder_->Shutdown();
            encoder_.reset();
        }
        const bool clientAllowsH264 = (clientCodecMask_.load() & protocol::kCodecMaskH264) != 0;
        encoder_ = CreateBestEncoder(clientAllowsH264);
        if (encoder_) {
            activeCodec_.store(encoder_->Codec());
            forceIdr_.store(true);
            DriverLog("VideoPipeline: Active encoder -> %s (%ux%u @ %ufps, %ukbps)",
                      encoder_->Name(), streamWidth_.load(), streamHeight_.load(),
                      fps_.load(), bitrateKbps_.load());
            return true;
        }
        activeCodec_.store(protocol::VideoCodec::Unknown);
        return false;
    }

    if (bitrateDirty_.exchange(false) && encoder_) {
        encoder_->UpdateBitrate(bitrateKbps_.load());
    }
    return true;
}

void VideoPipeline::EncodeLoop() {
    DriverLog("VideoPipeline: Encode thread started");
    auto statsWindowStart = std::chrono::steady_clock::now();
    uint64_t statsFrames = 0;
    uint64_t statsEncodeUs = 0;
    uint64_t statsBytes = 0;

    while (running_.load()) {
        uint64_t ptsUs = 0;
        {
            std::unique_lock<std::mutex> lock(wakeMutex_);
            wakeCv_.wait(lock, [this]() {
                return !running_.load() || hasPendingFrame_ || reinitRequested_.load();
            });
            if (!running_.load()) break;
            if (!hasPendingFrame_) {
                EnsureEncoderInitialized();
                continue;
            }
            ptsUs = pendingPtsUs_;
            hasPendingFrame_ = false;
        }

        if (!EnsureEncoderInitialized()) continue;

        uint32_t srcW = 0, srcH = 0;
        auto tex = capture_.AcquireReadTexture(srcW, srcH);
        if (!tex) continue;

        const bool idr = forceIdr_.exchange(false);
        const auto encStart = std::chrono::steady_clock::now();
        EncodedPacket packet;
        if (encoder_->EncodeTexture(tex.Get(), srcW, srcH, ptsUs, idr, packet)) {
            const uint64_t encUs = static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::microseconds>(
                    std::chrono::steady_clock::now() - encStart).count());
            ++statsFrames;
            statsEncodeUs += encUs;
            statsBytes += packet.data.size();

            if (onEncoded_) {
                onEncoded_(std::move(packet));
            }
        }

        const auto now = std::chrono::steady_clock::now();
        const double windowSec = std::chrono::duration<double>(now - statsWindowStart).count();
        if (windowSec >= 5.0) {
            if (statsFrames > 0) {
                const double fps = static_cast<double>(statsFrames) / windowSec;
                const double avgEncMs = (static_cast<double>(statsEncodeUs) / static_cast<double>(statsFrames)) / 1000.0;
                const double mbps = (static_cast<double>(statsBytes) * 8.0) / (windowSec * 1e6);
                DriverLog("VideoPipeline: %.1f fps | enc=%s avg=%.2fms | %.1f Mbps (%ux%u)",
                          fps, encoder_ ? encoder_->Name() : "none", avgEncMs, mbps,
                          streamWidth_.load(), streamHeight_.load());
            }
            statsWindowStart = now;
            statsFrames = 0;
            statsEncodeUs = 0;
            statsBytes = 0;
        }
    }
    DriverLog("VideoPipeline: Encode thread ended");
}

} // namespace lightvr::video
