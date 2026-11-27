#pragma once

#include "protocol/wire_protocol.h"

#include <d3d11.h>
#include <cstdint>
#include <mutex>
#include <vector>

namespace lightvr::video {

struct EncodedPacket {
    protocol::VideoCodec codec = protocol::VideoCodec::H264;
    bool isKeyframe = false;
    bool hasCsd = false;
    uint64_t timestampUs = 0;
    std::vector<uint8_t> data;
};

class IVideoEncoder {
public:
    virtual ~IVideoEncoder() = default;

    virtual const char* Name() const = 0;
    virtual protocol::VideoCodec Codec() const = 0;

    virtual bool Initialize(
        ID3D11Device* device,
        ID3D11DeviceContext* context,
        std::mutex* contextMutex,
        uint32_t dstWidth,
        uint32_t dstHeight,
        uint32_t fps,
        uint32_t bitrateKbps) = 0;

    virtual void Shutdown() = 0;
    virtual bool IsInitialized() const = 0;

    virtual bool UpdateBitrate(uint32_t bitrateKbps) = 0;

    virtual bool EncodeTexture(
        ID3D11Texture2D* srcTexture,
        uint32_t srcWidth,
        uint32_t srcHeight,
        uint64_t ptsUs,
        bool forceIdr,
        EncodedPacket& outPacket) = 0;
};

} // namespace lightvr::video
