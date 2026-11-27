#pragma once

#include "video_encoder.h"
#include "d3d11_video_converter.h"

#include <memory>

class NvEncoderD3D11;

namespace lightvr::video {

class NvencD3D11Encoder final : public IVideoEncoder {
public:
    NvencD3D11Encoder();
    ~NvencD3D11Encoder() override;

    static bool IsAvailable();

    const char* Name() const override { return "NVENC-D3D11"; }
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
    std::unique_ptr<NvEncoderD3D11> encoder_;
    D3D11VideoConverter converter_;
    uint32_t width_ = 0;
    uint32_t height_ = 0;
    uint32_t fps_ = 90;
    uint32_t bitrateKbps_ = 30000;
    bool initialized_ = false;
    bool needFirstIdr_ = true;
};

} // namespace lightvr::video
