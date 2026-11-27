#pragma once

#include "video_encoder.h"
#include "d3d11_video_converter.h"

#include <wrl/client.h>

struct IWICImagingFactory;

namespace lightvr::video {

// Last-resort safe fallback encoder using reused WIC JPEG COM objects.
class JpegEncoder final : public IVideoEncoder {
public:
    explicit JpegEncoder(uint32_t qualityPercent = 75);
    ~JpegEncoder() override;

    const char* Name() const override { return "WIC-JPEG"; }
    protocol::VideoCodec Codec() const override { return protocol::VideoCodec::Jpeg; }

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

    bool UpdateBitrate(uint32_t /*bitrateKbps*/) override { return true; }

    bool EncodeTexture(
        ID3D11Texture2D* srcTexture,
        uint32_t srcWidth,
        uint32_t srcHeight,
        uint64_t ptsUs,
        bool forceIdr,
        EncodedPacket& outPacket) override;

private:
    float quality_ = 0.75f;
    bool comInitialized_ = false;
    bool initialized_ = false;

    ID3D11Device* device_ = nullptr;
    ID3D11DeviceContext* context_ = nullptr;
    std::mutex* contextMutex_ = nullptr;

    D3D11VideoConverter converter_;
    Microsoft::WRL::ComPtr<ID3D11Texture2D> gpuBgra_;
    Microsoft::WRL::ComPtr<ID3D11Texture2D> stagingBgra_;
    Microsoft::WRL::ComPtr<IWICImagingFactory> wicFactory_;

    uint32_t width_ = 0;
    uint32_t height_ = 0;
};

} // namespace lightvr::video
