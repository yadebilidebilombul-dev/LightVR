#include "d3d11_video_converter.h"
#include "driverlog.h"

namespace lightvr::video {

bool D3D11VideoConverter::Initialize(
    ID3D11Device* device,
    ID3D11DeviceContext* context,
    std::mutex* contextMutex,
    uint32_t srcWidth,
    uint32_t srcHeight,
    uint32_t dstWidth,
    uint32_t dstHeight) {
    Shutdown();
    if (!device || !context || dstWidth == 0 || dstHeight == 0) return false;

    device_ = device;
    context_ = context;
    contextMutex_ = contextMutex;
    dstWidth_ = dstWidth;
    dstHeight_ = dstHeight;

    HRESULT hr = device_->QueryInterface(IID_PPV_ARGS(&videoDevice_));
    if (FAILED(hr) || !videoDevice_) {
        DriverLog("D3D11VideoConverter: ID3D11VideoDevice unavailable (0x%08lx)", hr);
        return false;
    }

    hr = context_->QueryInterface(IID_PPV_ARGS(&videoContext_));
    if (FAILED(hr) || !videoContext_) {
        DriverLog("D3D11VideoConverter: ID3D11VideoContext unavailable (0x%08lx)", hr);
        return false;
    }

    return EnsureEnumerator(srcWidth > 0 ? srcWidth : dstWidth, srcHeight > 0 ? srcHeight : dstHeight);
}

void D3D11VideoConverter::Shutdown() {
    inViews_.clear();
    outViews_.clear();
    vp_.Reset();
    vpEnum_.Reset();
    videoContext_.Reset();
    videoDevice_.Reset();
    device_ = nullptr;
    context_ = nullptr;
    contextMutex_ = nullptr;
    srcWidth_ = 0;
    srcHeight_ = 0;
    dstWidth_ = 0;
    dstHeight_ = 0;
}

bool D3D11VideoConverter::EnsureEnumerator(uint32_t srcW, uint32_t srcH) {
    if (vp_ && vpEnum_ && srcWidth_ == srcW && srcHeight_ == srcH) {
        return true;
    }

    inViews_.clear();
    outViews_.clear();
    vp_.Reset();
    vpEnum_.Reset();

    D3D11_VIDEO_PROCESSOR_CONTENT_DESC desc{};
    desc.InputFrameFormat = D3D11_VIDEO_FRAME_FORMAT_PROGRESSIVE;
    desc.InputWidth = srcW;
    desc.InputHeight = srcH;
    desc.OutputWidth = dstWidth_;
    desc.OutputHeight = dstHeight_;
    desc.Usage = D3D11_VIDEO_USAGE_PLAYBACK_NORMAL;

    HRESULT hr = videoDevice_->CreateVideoProcessorEnumerator(&desc, &vpEnum_);
    if (FAILED(hr) || !vpEnum_) {
        DriverLog("D3D11VideoConverter: CreateVideoProcessorEnumerator failed (0x%08lx)", hr);
        return false;
    }

    hr = videoDevice_->CreateVideoProcessor(vpEnum_.Get(), 0, &vp_);
    if (FAILED(hr) || !vp_) {
        DriverLog("D3D11VideoConverter: CreateVideoProcessor failed (0x%08lx)", hr);
        return false;
    }

    srcWidth_ = srcW;
    srcHeight_ = srcH;
    return true;
}

bool D3D11VideoConverter::Convert(ID3D11Texture2D* srcTex, ID3D11Texture2D* dstTex) {
    if (!videoDevice_ || !videoContext_ || !srcTex || !dstTex) return false;

    D3D11_TEXTURE2D_DESC sDesc{};
    srcTex->GetDesc(&sDesc);
    if (!EnsureEnumerator(sDesc.Width, sDesc.Height)) {
        return false;
    }

    auto inIt = inViews_.find(srcTex);
    if (inIt == inViews_.end()) {
        if (inViews_.size() > 8) inViews_.clear();
        D3D11_VIDEO_PROCESSOR_INPUT_VIEW_DESC ivd{};
        ivd.FourCC = 0;
        ivd.ViewDimension = D3D11_VPIV_DIMENSION_TEXTURE2D;
        Microsoft::WRL::ComPtr<ID3D11VideoProcessorInputView> piv;
        HRESULT hr = videoDevice_->CreateVideoProcessorInputView(srcTex, vpEnum_.Get(), &ivd, &piv);
        if (FAILED(hr)) {
            DriverLog("D3D11VideoConverter: CreateVideoProcessorInputView failed (0x%08lx)", hr);
            return false;
        }
        inIt = inViews_.emplace(srcTex, piv).first;
    }

    auto outIt = outViews_.find(dstTex);
    if (outIt == outViews_.end()) {
        if (outViews_.size() > 16) outViews_.clear();
        D3D11_VIDEO_PROCESSOR_OUTPUT_VIEW_DESC ovd{};
        ovd.ViewDimension = D3D11_VPOV_DIMENSION_TEXTURE2D;
        Microsoft::WRL::ComPtr<ID3D11VideoProcessorOutputView> pov;
        HRESULT hr = videoDevice_->CreateVideoProcessorOutputView(dstTex, vpEnum_.Get(), &ovd, &pov);
        if (FAILED(hr)) {
            DriverLog("D3D11VideoConverter: CreateVideoProcessorOutputView failed (0x%08lx)", hr);
            return false;
        }
        outIt = outViews_.emplace(dstTex, pov).first;
    }

    D3D11_VIDEO_PROCESSOR_STREAM stream{};
    stream.Enable = TRUE;
    stream.pInputSurface = inIt->second.Get();

    HRESULT hr = S_OK;
    if (contextMutex_) {
        std::lock_guard<std::mutex> lock(*contextMutex_);
        hr = videoContext_->VideoProcessorBlt(vp_.Get(), outIt->second.Get(), 0, 1, &stream);
    } else {
        hr = videoContext_->VideoProcessorBlt(vp_.Get(), outIt->second.Get(), 0, 1, &stream);
    }
    return SUCCEEDED(hr);
}

} // namespace lightvr::video
