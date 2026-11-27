#include "nvenc_d3d11_encoder.h"
#include "driverlog.h"

#include "nvEncodeAPI.h"
#include "NvEncoderD3D11.h"

#include <algorithm>
#include <cstring>

namespace simplelogger {
class Logger;
}
simplelogger::Logger* logger = nullptr;

namespace lightvr::video {

namespace {

bool AnnexBContainsIdr(const std::vector<uint8_t>& bs) {
    for (size_t i = 0; i + 4 < bs.size(); ++i) {
        if (bs[i] == 0x00 && bs[i + 1] == 0x00) {
            size_t scLen = 0;
            if (bs[i + 2] == 0x01) {
                scLen = 3;
            } else if (i + 5 < bs.size() && bs[i + 2] == 0x00 && bs[i + 3] == 0x01) {
                scLen = 4;
            }
            if (scLen > 0) {
                const uint8_t nalType = bs[i + scLen] & 0x1F;
                if (nalType == 5) return true;
                i += scLen;
            }
        }
    }
    return false;
}

} // namespace

NvencD3D11Encoder::NvencD3D11Encoder() = default;

NvencD3D11Encoder::~NvencD3D11Encoder() {
    Shutdown();
}

bool NvencD3D11Encoder::IsAvailable() {
    HMODULE mod = LoadLibraryA("nvEncodeAPI64.dll");
    if (!mod) {
        return false;
    }
    using FnMaxVer = NVENCSTATUS(NVENCAPI*)(uint32_t*);
    auto fnMaxVer = reinterpret_cast<FnMaxVer>(GetProcAddress(mod, "NvEncodeAPIGetMaxSupportedVersion"));
    uint32_t maxVer = 0;
    const bool ok = (fnMaxVer && fnMaxVer(&maxVer) == NV_ENC_SUCCESS);
    FreeLibrary(mod);
    if (ok) {
        const uint32_t driverMaj = (maxVer >> 4);
        const uint32_t driverMin = (maxVer & 0x0F);
        DriverLog("NvencD3D11Encoder: Driver max NVENC API %u.%u (required %u.%u)",
                  driverMaj, driverMin, NVENCAPI_MAJOR_VERSION, NVENCAPI_MINOR_VERSION);
        const uint32_t required = (NVENCAPI_MAJOR_VERSION << 4) | NVENCAPI_MINOR_VERSION;
        return maxVer >= required;
    }
    return false;
}

bool NvencD3D11Encoder::Initialize(
    ID3D11Device* device,
    ID3D11DeviceContext* context,
    std::mutex* contextMutex,
    uint32_t dstWidth,
    uint32_t dstHeight,
    uint32_t fps,
    uint32_t bitrateKbps) {
    Shutdown();
    if (!device || !context || dstWidth == 0 || dstHeight == 0) return false;
    if (!IsAvailable()) {
        DriverLog("NvencD3D11Encoder: nvEncodeAPI64.dll unavailable or API version mismatch");
        return false;
    }

    try {
        encoder_ = std::make_unique<NvEncoderD3D11>(
            device,
            dstWidth,
            dstHeight,
            NV_ENC_BUFFER_FORMAT_NV12,
            0,      // zero extra output delay
            false,  // motion estimation only
            false); // output in CPU bitstream buffer

        NV_ENC_INITIALIZE_PARAMS initParams = {NV_ENC_INITIALIZE_PARAMS_VER};
        NV_ENC_CONFIG encodeConfig = {NV_ENC_CONFIG_VER};
        initParams.encodeConfig = &encodeConfig;

        encoder_->CreateDefaultEncoderParams(
            &initParams,
            NV_ENC_CODEC_H264_GUID,
            NV_ENC_PRESET_P1_GUID,
            NV_ENC_TUNING_INFO_ULTRA_LOW_LATENCY);

        const uint32_t clampedFps = std::clamp<uint32_t>(fps, 30, 144);
        const uint32_t bps = std::clamp<uint32_t>(bitrateKbps, 1000, 100000) * 1000u;

        initParams.frameRateNum = clampedFps;
        initParams.frameRateDen = 1;
        initParams.enablePTD = 1;

        encodeConfig.gopLength = NVENC_INFINITE_GOPLENGTH;
        encodeConfig.frameIntervalP = 1; // IPPPP (no B-frames -> minimum latency)
        encodeConfig.rcParams.rateControlMode = NV_ENC_PARAMS_RC_CBR;
        encodeConfig.rcParams.averageBitRate = bps;
        encodeConfig.rcParams.maxBitRate = bps;
        encodeConfig.rcParams.vbvBufferSize = (bps / clampedFps) * 2u;
        encodeConfig.rcParams.vbvInitialDelay = encodeConfig.rcParams.vbvBufferSize;
        encodeConfig.encodeCodecConfig.h264Config.repeatSPSPPS = 1;
        encodeConfig.encodeCodecConfig.h264Config.idrPeriod = NVENC_INFINITE_GOPLENGTH;
        encodeConfig.encodeCodecConfig.h264Config.disableSPSPPS = 0;

        encoder_->CreateEncoder(&initParams);

        if (!converter_.Initialize(device, context, contextMutex, dstWidth, dstHeight, dstWidth, dstHeight)) {
            Shutdown();
            return false;
        }

        width_ = dstWidth;
        height_ = dstHeight;
        fps_ = clampedFps;
        bitrateKbps_ = bitrateKbps;
        needFirstIdr_ = true;
        initialized_ = true;
        DriverLog("NvencD3D11Encoder: Initialized %ux%u @ %ufps CBR=%ukbps (P1 ultra-low-latency)",
                  width_, height_, fps_, bitrateKbps_);
        return true;
    } catch (const std::exception& e) {
        DriverLog("NvencD3D11Encoder: Init exception: %s", e.what());
        Shutdown();
        return false;
    }
}

void NvencD3D11Encoder::Shutdown() {
    if (encoder_) {
        try {
            std::vector<NvEncOutputFrame> flushPackets;
            if (initialized_) {
                encoder_->EndEncode(flushPackets);
            }
            encoder_->DestroyEncoder();
        } catch (...) {
        }
        encoder_.reset();
    }
    converter_.Shutdown();
    initialized_ = false;
    needFirstIdr_ = true;
}

bool NvencD3D11Encoder::UpdateBitrate(uint32_t bitrateKbps) {
    if (!initialized_ || !encoder_) return false;
    const uint32_t bps = std::clamp<uint32_t>(bitrateKbps, 1000, 100000) * 1000u;
    try {
        NV_ENC_RECONFIGURE_PARAMS reconf = {NV_ENC_RECONFIGURE_PARAMS_VER};
        NV_ENC_INITIALIZE_PARAMS initParams = {NV_ENC_INITIALIZE_PARAMS_VER};
        NV_ENC_CONFIG encodeConfig = {NV_ENC_CONFIG_VER};
        initParams.encodeConfig = &encodeConfig;

        encoder_->GetInitializeParams(&initParams);
        encodeConfig.rcParams.rateControlMode = NV_ENC_PARAMS_RC_CBR;
        encodeConfig.rcParams.averageBitRate = bps;
        encodeConfig.rcParams.maxBitRate = bps;
        encodeConfig.rcParams.vbvBufferSize = (bps / fps_) * 2u;
        encodeConfig.rcParams.vbvInitialDelay = encodeConfig.rcParams.vbvBufferSize;

        reconf.reInitEncodeParams = initParams;
        reconf.forceIDR = 1;
        if (encoder_->Reconfigure(&reconf)) {
            bitrateKbps_ = bitrateKbps;
            needFirstIdr_ = false;
            DriverLog("NvencD3D11Encoder: Reconfigured bitrate to %u kbps", bitrateKbps_);
            return true;
        }
    } catch (const std::exception& e) {
        DriverLog("NvencD3D11Encoder: Reconfigure exception: %s", e.what());
    }
    return false;
}

bool NvencD3D11Encoder::EncodeTexture(
    ID3D11Texture2D* srcTexture,
    uint32_t /*srcWidth*/,
    uint32_t /*srcHeight*/,
    uint64_t ptsUs,
    bool forceIdr,
    EncodedPacket& outPacket) {
    if (!initialized_ || !encoder_ || !srcTexture) return false;

    try {
        const NvEncInputFrame* inputFrame = encoder_->GetNextInputFrame();
        if (!inputFrame || !inputFrame->inputPtr) return false;

        auto* nv12Tex = reinterpret_cast<ID3D11Texture2D*>(inputFrame->inputPtr);
        if (!converter_.Convert(srcTexture, nv12Tex)) {
            return false;
        }

        NV_ENC_PIC_PARAMS picParams = {NV_ENC_PIC_PARAMS_VER};
        picParams.inputTimeStamp = ptsUs;
        if (forceIdr || needFirstIdr_) {
            picParams.encodePicFlags = NV_ENC_PIC_FLAG_FORCEIDR | NV_ENC_PIC_FLAG_OUTPUT_SPSPPS;
            needFirstIdr_ = false;
        }

        std::vector<NvEncOutputFrame> outFrames;
        encoder_->EncodeFrame(outFrames, &picParams);
        if (outFrames.empty() || outFrames[0].frame.empty()) {
            return false;
        }

        outPacket.codec = protocol::VideoCodec::H264;
        outPacket.timestampUs = ptsUs;
        if (outFrames.size() == 1) {
            outPacket.data = std::move(outFrames[0].frame);
        } else {
            outPacket.data.clear();
            for (const auto& f : outFrames) {
                outPacket.data.insert(outPacket.data.end(), f.frame.begin(), f.frame.end());
            }
        }
        outPacket.isKeyframe = (outFrames[0].pictureType == NV_ENC_PIC_TYPE_IDR) || AnnexBContainsIdr(outPacket.data);
        outPacket.hasCsd = outPacket.isKeyframe;
        return !outPacket.data.empty();
    } catch (const std::exception& e) {
        DriverLog("NvencD3D11Encoder: EncodeFrame failed: %s", e.what());
        return false;
    }
}

} // namespace lightvr::video
