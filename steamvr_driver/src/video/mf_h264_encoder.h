#pragma once

#include "video_encoder.h"
#include "d3d11_video_converter.h"

#include <mftransform.h>
#include <strmif.h>
#include <wrl/client.h>

namespace lightvr::video {

// Fallback H.264 encoder using Windows MediaFoundation MFT (supports Intel/AMD/software).
class MfH264Encoder final : public IVideoEncoder {
public:
    MfH264Encoder() = default;
    ~MfH264Encoder() override;

    const char* Name() const override { return "MediaFoundation-H264"; }
    protocol::VideoCodec Codec() const override { return protocol::VideoCodec::H264; }

    bool Initialize(
        ID3D11Device* device,
        ID3D11DeviceContext* context,
        std::mutex* contextMutex,
        uint32_t dstWidth,
        uint32_t dstHeight,
        uint32_t fps,
        uint32_t bitrateKbps) override;

    void Shutdown() override;
    bool IsInitialized() const override { return initialized_; }

    bool UpdateBitrate(uint32_t bitrateKbps) override;

    bool EncodeTexture(
        ID3D11Texture2D* srcTexture,
        uint32_t srcWidth,
        uint32_t srcHeight,
        uint64_t ptsUs,
        bool forceIdr,
        EncodedPacket& outPacket) override;

private:
    bool mfStarted_ = false;
    bool comInitialized_ = false;
    bool initialized_ = false;
    bool needFirstIdr_ = true;

    ID3D11Device* device_ = nullptr;
    ID3D11DeviceContext* context_ = nullptr;
    std::mutex* contextMutex_ = nullptr;

    D3D11VideoConverter converter_;
    Microsoft::WRL::ComPtr<ID3D11Texture2D> gpuNv12_;
    Microsoft::WRL::ComPtr<ID3D11Texture2D> stagingNv12_;
    Microsoft::WRL::ComPtr<IMFTransform> mft_;
    Microsoft::WRL::ComPtr<ICodecAPI> codecApi_;

    uint32_t width_ = 0;
    uint32_t height_ = 0;
    uint32_t fps_ = 90;
    uint32_t bitrateKbps_ = 15000;
};

} // namespace lightvr::video
