#include "mf_h264_encoder.h"
#include "driverlog.h"

#include <codecapi.h>
#include <mfapi.h>
#include <mferror.h>
#include <mfidl.h>
#include <mftransform.h>
#include <strmif.h>

#include <algorithm>
#include <cstring>

namespace lightvr::video {

namespace {

bool AnnexBHasIdr(const std::vector<uint8_t>& bs) {
    for (size_t i = 0; i + 4 < bs.size(); ++i) {
        if (bs[i] == 0 && bs[i + 1] == 0 &&
            (bs[i + 2] == 1 || (bs[i + 2] == 0 && i + 4 < bs.size() && bs[i + 3] == 1))) {
            const size_t scLen = (bs[i + 2] == 1) ? 3 : 4;
            if ((bs[i + scLen] & 0x1F) == 5) return true;
        }
    }
    return false;
}

} // namespace

MfH264Encoder::~MfH264Encoder() {
    Shutdown();
}

bool MfH264Encoder::Initialize(
    ID3D11Device* device,
    ID3D11DeviceContext* context,
    std::mutex* contextMutex,
    uint32_t dstWidth,
    uint32_t dstHeight,
    uint32_t fps,
    uint32_t bitrateKbps) {
    Shutdown();
    if (!device || !context || dstWidth == 0 || dstHeight == 0) return false;

    HRESULT hr = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    if (SUCCEEDED(hr)) {
        comInitialized_ = true;
    }

    hr = MFStartup(MF_VERSION, MFSTARTUP_NOSOCKET);
    if (FAILED(hr)) {
        DriverLog("MfH264Encoder: MFStartup failed (0x%08lx)", hr);
        Shutdown();
        return false;
    }
    mfStarted_ = true;

    MFT_REGISTER_TYPE_INFO inInfo{MFMediaType_Video, MFVideoFormat_NV12};
    MFT_REGISTER_TYPE_INFO outInfo{MFMediaType_Video, MFVideoFormat_H264};
    IMFActivate** activates = nullptr;
    UINT32 count = 0;
    hr = MFTEnumEx(
        MFT_CATEGORY_VIDEO_ENCODER,
        MFT_ENUM_FLAG_SYNCMFT | MFT_ENUM_FLAG_LOCALMFT | MFT_ENUM_FLAG_SORTANDFILTER,
        &inInfo,
        &outInfo,
        &activates,
        &count);

    if (FAILED(hr) || count == 0) {
        DriverLog("MfH264Encoder: No synchronous H.264 MFT available (hr=0x%08lx, count=%u)", hr, count);
        Shutdown();
        return false;
    }

    hr = activates[0]->ActivateObject(IID_PPV_ARGS(&mft_));
    for (UINT32 i = 0; i < count; ++i) {
        activates[i]->Release();
    }
    CoTaskMemFree(activates);

    if (FAILED(hr) || !mft_) {
        DriverLog("MfH264Encoder: ActivateObject failed (0x%08lx)", hr);
        Shutdown();
        return false;
    }

    width_ = dstWidth;
    height_ = dstHeight;
    fps_ = std::clamp<uint32_t>(fps, 30, 144);
    bitrateKbps_ = std::clamp<uint32_t>(bitrateKbps, 1000, 80000);
    const UINT32 bps = bitrateKbps_ * 1000u;

    if (SUCCEEDED(mft_.As(&codecApi_)) && codecApi_) {
        VARIANT v{};
        VariantInit(&v);
        v.vt = VT_UI4;
        v.ulVal = eAVEncCommonRateControlMode_CBR;
        codecApi_->SetValue(&CODECAPI_AVEncCommonRateControlMode, &v);

        v.ulVal = bps;
        codecApi_->SetValue(&CODECAPI_AVEncCommonMeanBitRate, &v);

        v.ulVal = fps_ * 2u;
        codecApi_->SetValue(&CODECAPI_AVEncMPVGOPSize, &v);

        VARIANT vb{};
        VariantInit(&vb);
        vb.vt = VT_BOOL;
        vb.boolVal = VARIANT_TRUE;
        codecApi_->SetValue(&CODECAPI_AVLowLatencyMode, &vb);
    }

    Microsoft::WRL::ComPtr<IMFMediaType> outType;
    MFCreateMediaType(&outType);
    outType->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video);
    outType->SetGUID(MF_MT_SUBTYPE, MFVideoFormat_H264);
    outType->SetUINT32(MF_MT_AVG_BITRATE, bps);
    outType->SetUINT32(MF_MT_INTERLACE_MODE, MFVideoInterlace_Progressive);
    outType->SetUINT32(MF_MT_MPEG2_PROFILE, eAVEncH264VProfile_Main);
    MFSetAttributeSize(outType.Get(), MF_MT_FRAME_SIZE, width_, height_);
    MFSetAttributeRatio(outType.Get(), MF_MT_FRAME_RATE, fps_, 1);
    hr = mft_->SetOutputType(0, outType.Get(), 0);
    if (FAILED(hr)) {
        DriverLog("MfH264Encoder: SetOutputType failed (0x%08lx)", hr);
        Shutdown();
        return false;
    }

    Microsoft::WRL::ComPtr<IMFMediaType> inType;
    MFCreateMediaType(&inType);
    inType->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video);
    inType->SetGUID(MF_MT_SUBTYPE, MFVideoFormat_NV12);
    inType->SetUINT32(MF_MT_INTERLACE_MODE, MFVideoInterlace_Progressive);
    MFSetAttributeSize(inType.Get(), MF_MT_FRAME_SIZE, width_, height_);
    MFSetAttributeRatio(inType.Get(), MF_MT_FRAME_RATE, fps_, 1);
    hr = mft_->SetInputType(0, inType.Get(), 0);
    if (FAILED(hr)) {
        DriverLog("MfH264Encoder: SetInputType failed (0x%08lx)", hr);
        Shutdown();
        return false;
    }

    mft_->ProcessMessage(MFT_MESSAGE_NOTIFY_BEGIN_STREAMING, 0);
    mft_->ProcessMessage(MFT_MESSAGE_NOTIFY_START_OF_STREAM, 0);

    device_ = device;
    context_ = context;
    contextMutex_ = contextMutex;

    D3D11_TEXTURE2D_DESC td{};
    td.Width = width_;
    td.Height = height_;
    td.MipLevels = 1;
    td.ArraySize = 1;
    td.Format = DXGI_FORMAT_NV12;
    td.SampleDesc.Count = 1;
    td.Usage = D3D11_USAGE_DEFAULT;
    td.BindFlags = D3D11_BIND_RENDER_TARGET;
    hr = device_->CreateTexture2D(&td, nullptr, &gpuNv12_);

    td.Usage = D3D11_USAGE_STAGING;
    td.BindFlags = 0;
    td.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
    hr |= device_->CreateTexture2D(&td, nullptr, &stagingNv12_);

    if (FAILED(hr) || !converter_.Initialize(device_, context_, contextMutex_, width_, height_, width_, height_)) {
        DriverLog("MfH264Encoder: Failed creating NV12 textures/converter");
        Shutdown();
        return false;
    }

    initialized_ = true;
    needFirstIdr_ = true;
    DriverLog("MfH264Encoder: Initialized %ux%u @ %ufps CBR=%ukbps", width_, height_, fps_, bitrateKbps_);
    return true;
}

void MfH264Encoder::Shutdown() {
    if (mft_) {
        mft_->ProcessMessage(MFT_MESSAGE_NOTIFY_END_OF_STREAM, 0);
        mft_->ProcessMessage(MFT_MESSAGE_COMMAND_FLUSH, 0);
    }
    codecApi_.Reset();
    mft_.Reset();
    converter_.Shutdown();
    gpuNv12_.Reset();
    stagingNv12_.Reset();
    device_ = nullptr;
    context_ = nullptr;
    contextMutex_ = nullptr;
    initialized_ = false;
    if (mfStarted_) {
        MFShutdown();
        mfStarted_ = false;
    }
    if (comInitialized_) {
        CoUninitialize();
        comInitialized_ = false;
    }
}

bool MfH264Encoder::UpdateBitrate(uint32_t bitrateKbps) {
    if (!initialized_ || !codecApi_) return false;
    const uint32_t bps = std::clamp<uint32_t>(bitrateKbps, 1000, 80000) * 1000u;
    VARIANT v{};
    VariantInit(&v);
    v.vt = VT_UI4;
    v.ulVal = bps;
    if (SUCCEEDED(codecApi_->SetValue(&CODECAPI_AVEncCommonMeanBitRate, &v))) {
        bitrateKbps_ = bitrateKbps;
        return true;
    }
    return false;
}

bool MfH264Encoder::EncodeTexture(
    ID3D11Texture2D* srcTexture,
    uint32_t /*srcWidth*/,
    uint32_t /*srcHeight*/,
    uint64_t ptsUs,
    bool forceIdr,
    EncodedPacket& outPacket) {
    if (!initialized_ || !mft_ || !srcTexture) return false;

    if (!converter_.Convert(srcTexture, gpuNv12_.Get())) {
        return false;
    }

    const UINT32 nv12Bytes = width_ * height_ * 3u / 2u;
    Microsoft::WRL::ComPtr<IMFMediaBuffer> inBuf;
    if (FAILED(MFCreateMemoryBuffer(nv12Bytes, &inBuf))) return false;

    BYTE* dstPtr = nullptr;
    if (FAILED(inBuf->Lock(&dstPtr, nullptr, nullptr))) return false;

    bool mappedOk = false;
    {
        std::lock_guard<std::mutex> lock(*contextMutex_);
        context_->CopyResource(stagingNv12_.Get(), gpuNv12_.Get());
        D3D11_MAPPED_SUBRESOURCE map{};
        if (SUCCEEDED(context_->Map(stagingNv12_.Get(), 0, D3D11_MAP_READ, 0, &map))) {
            const uint8_t* srcY = static_cast<const uint8_t*>(map.pData);
            const uint8_t* srcUV = srcY + static_cast<size_t>(map.RowPitch) * height_;
            uint8_t* outY = dstPtr;
            uint8_t* outUV = dstPtr + static_cast<size_t>(width_) * height_;
            for (uint32_t r = 0; r < height_; ++r) {
                std::memcpy(outY + r * width_, srcY + r * map.RowPitch, width_);
            }
            for (uint32_t r = 0; r < height_ / 2; ++r) {
                std::memcpy(outUV + r * width_, srcUV + r * map.RowPitch, width_);
            }
            context_->Unmap(stagingNv12_.Get(), 0);
            mappedOk = true;
        }
    }
    inBuf->Unlock();
    if (!mappedOk) return false;

    inBuf->SetCurrentLength(nv12Bytes);
    Microsoft::WRL::ComPtr<IMFSample> inSample;
    if (FAILED(MFCreateSample(&inSample))) return false;
    inSample->AddBuffer(inBuf.Get());
    inSample->SetSampleTime(static_cast<LONGLONG>(ptsUs * 10ULL));
    inSample->SetSampleDuration(static_cast<LONGLONG>(10000000ULL / fps_));

    if ((forceIdr || needFirstIdr_) && codecApi_) {
        VARIANT vk{};
        VariantInit(&vk);
        vk.vt = VT_UI4;
        vk.ulVal = 1;
        codecApi_->SetValue(&CODECAPI_AVEncVideoForceKeyFrame, &vk);
        needFirstIdr_ = false;
    }

    HRESULT hr = mft_->ProcessInput(0, inSample.Get(), 0);
    if (FAILED(hr)) return false;

    outPacket.data.clear();
    outPacket.codec = protocol::VideoCodec::H264;
    outPacket.timestampUs = ptsUs;
    outPacket.isKeyframe = false;
    outPacket.hasCsd = false;

    MFT_OUTPUT_STREAM_INFO streamInfo{};
    mft_->GetOutputStreamInfo(0, &streamInfo);

    while (true) {
        MFT_OUTPUT_DATA_BUFFER outData{};
        Microsoft::WRL::ComPtr<IMFSample> allocatedSample;
        if ((streamInfo.dwFlags & MFT_OUTPUT_STREAM_PROVIDES_SAMPLES) == 0) {
            if (FAILED(MFCreateSample(&allocatedSample))) break;
            Microsoft::WRL::ComPtr<IMFMediaBuffer> ob;
            const DWORD outSize = std::max<DWORD>(streamInfo.cbSize, width_ * height_);
            if (FAILED(MFCreateMemoryBuffer(outSize, &ob))) break;
            allocatedSample->AddBuffer(ob.Get());
            outData.pSample = allocatedSample.Get();
        }

        DWORD status = 0;
        hr = mft_->ProcessOutput(0, 1, &outData, &status);
        if (hr == MF_E_TRANSFORM_NEED_MORE_INPUT) {
            break;
        }
        if (hr == MF_E_TRANSFORM_STREAM_CHANGE) {
            Microsoft::WRL::ComPtr<IMFMediaType> avail;
            if (SUCCEEDED(mft_->GetOutputAvailableType(0, 0, &avail))) {
                mft_->SetOutputType(0, avail.Get(), 0);
                mft_->GetOutputStreamInfo(0, &streamInfo);
            }
            if (outData.pSample && !allocatedSample) outData.pSample->Release();
            if (outData.pEvents) outData.pEvents->Release();
            continue;
        }
        if (SUCCEEDED(hr) && outData.pSample) {
            Microsoft::WRL::ComPtr<IMFMediaBuffer> mb;
            if (SUCCEEDED(outData.pSample->ConvertToContiguousBuffer(&mb))) {
                BYTE* p = nullptr;
                DWORD len = 0;
                if (SUCCEEDED(mb->Lock(&p, nullptr, &len)) && p && len > 0) {
                    outPacket.data.insert(outPacket.data.end(), p, p + len);
                    mb->Unlock();
                }
            }
        }
        if (outData.pSample && !allocatedSample) outData.pSample->Release();
        if (outData.pEvents) outData.pEvents->Release();
        if (FAILED(hr)) break;
    }

    if (outPacket.data.empty()) return false;
    outPacket.isKeyframe = AnnexBHasIdr(outPacket.data);
    outPacket.hasCsd = outPacket.isKeyframe;
    return true;
}

} // namespace lightvr::video
