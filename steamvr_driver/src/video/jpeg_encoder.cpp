#include "jpeg_encoder.h"
#include "driverlog.h"

#include <wincodec.h>
#include <shlwapi.h>

#include <algorithm>
#include <cstring>

namespace lightvr::video {

JpegEncoder::JpegEncoder(uint32_t qualityPercent)
    : quality_(std::clamp(static_cast<float>(qualityPercent) / 100.0f, 0.2f, 0.95f)) {}

JpegEncoder::~JpegEncoder() {
    Shutdown();
}

bool JpegEncoder::Initialize(
    ID3D11Device* device,
    ID3D11DeviceContext* context,
    std::mutex* contextMutex,
    uint32_t dstWidth,
    uint32_t dstHeight,
    uint32_t /*fps*/,
    uint32_t /*bitrateKbps*/) {
    Shutdown();
    if (!device || !context || dstWidth == 0 || dstHeight == 0) return false;

    HRESULT hr = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    if (SUCCEEDED(hr)) {
        comInitialized_ = true;
    }

    hr = CoCreateInstance(
        CLSID_WICImagingFactory,
        nullptr,
        CLSCTX_INPROC_SERVER,
        IID_PPV_ARGS(&wicFactory_));
    if (FAILED(hr) || !wicFactory_) {
        DriverLog("JpegEncoder: WIC factory init failed (0x%08lx)", hr);
        Shutdown();
        return false;
    }

    device_ = device;
    context_ = context;
    contextMutex_ = contextMutex;
    width_ = dstWidth;
    height_ = dstHeight;

    D3D11_TEXTURE2D_DESC td{};
    td.Width = width_;
    td.Height = height_;
    td.MipLevels = 1;
    td.ArraySize = 1;
    td.Format = DXGI_FORMAT_B8G8R8A8_UNORM;
    td.SampleDesc.Count = 1;
    td.Usage = D3D11_USAGE_DEFAULT;
    td.BindFlags = D3D11_BIND_RENDER_TARGET;
    hr = device_->CreateTexture2D(&td, nullptr, &gpuBgra_);

    td.Usage = D3D11_USAGE_STAGING;
    td.BindFlags = 0;
    td.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
    hr |= device_->CreateTexture2D(&td, nullptr, &stagingBgra_);

    if (FAILED(hr) || !converter_.Initialize(device_, context_, contextMutex_, width_, height_, width_, height_)) {
        DriverLog("JpegEncoder: Failed creating BGRA staging/converter");
        Shutdown();
        return false;
    }

    initialized_ = true;
    DriverLog("JpegEncoder: Initialized %ux%u quality=%.0f%%", width_, height_, quality_ * 100.0f);
    return true;
}

void JpegEncoder::Shutdown() {
    wicFactory_.Reset();
    converter_.Shutdown();
    gpuBgra_.Reset();
    stagingBgra_.Reset();
    device_ = nullptr;
    context_ = nullptr;
    contextMutex_ = nullptr;
    initialized_ = false;
    if (comInitialized_) {
        CoUninitialize();
        comInitialized_ = false;
    }
}

bool JpegEncoder::EncodeTexture(
    ID3D11Texture2D* srcTexture,
    uint32_t /*srcWidth*/,
    uint32_t /*srcHeight*/,
    uint64_t ptsUs,
    bool /*forceIdr*/,
    EncodedPacket& outPacket) {
    if (!initialized_ || !wicFactory_ || !srcTexture) return false;
    if (!converter_.Convert(srcTexture, gpuBgra_.Get())) return false;

    std::vector<uint8_t> tightBgra(static_cast<size_t>(width_) * height_ * 4u);
    {
        std::lock_guard<std::mutex> lock(*contextMutex_);
        context_->CopyResource(stagingBgra_.Get(), gpuBgra_.Get());
        D3D11_MAPPED_SUBRESOURCE map{};
        if (FAILED(context_->Map(stagingBgra_.Get(), 0, D3D11_MAP_READ, 0, &map))) {
            return false;
        }
        const uint8_t* src = static_cast<const uint8_t*>(map.pData);
        const size_t rowBytes = static_cast<size_t>(width_) * 4u;
        for (uint32_t y = 0; y < height_; ++y) {
            std::memcpy(tightBgra.data() + y * rowBytes, src + y * map.RowPitch, rowBytes);
        }
        context_->Unmap(stagingBgra_.Get(), 0);
    }

    Microsoft::WRL::ComPtr<IStream> stream;
    if (FAILED(CreateStreamOnHGlobal(nullptr, TRUE, &stream))) return false;

    Microsoft::WRL::ComPtr<IWICBitmapEncoder> encoder;
    if (FAILED(wicFactory_->CreateEncoder(GUID_ContainerFormatJpeg, nullptr, &encoder))) return false;
    if (FAILED(encoder->Initialize(stream.Get(), WICBitmapEncoderNoCache))) return false;

    Microsoft::WRL::ComPtr<IWICBitmapFrameEncode> frame;
    Microsoft::WRL::ComPtr<IPropertyBag2> props;
    if (FAILED(encoder->CreateNewFrame(&frame, &props))) return false;
    if (props) {
        PROPBAG2 opt{};
        opt.pstrName = const_cast<LPOLESTR>(L"ImageQuality");
        VARIANT var{};
        VariantInit(&var);
        var.vt = VT_R4;
        var.fltVal = quality_;
        props->Write(1, &opt, &var);
    }
    if (FAILED(frame->Initialize(props.Get()))) return false;
    if (FAILED(frame->SetSize(width_, height_))) return false;

    WICPixelFormatGUID pf = GUID_WICPixelFormat32bppBGRA;
    if (FAILED(frame->SetPixelFormat(&pf))) return false;
    const UINT stride = width_ * 4u;
    if (FAILED(frame->WritePixels(height_, stride, stride * height_, tightBgra.data()))) return false;
    if (FAILED(frame->Commit())) return false;
    if (FAILED(encoder->Commit())) return false;

    HGLOBAL hMem = nullptr;
    if (FAILED(GetHGlobalFromStream(stream.Get(), &hMem)) || !hMem) return false;
    const SIZE_T sz = GlobalSize(hMem);
    void* ptr = GlobalLock(hMem);
    if (!ptr || sz == 0) {
        if (ptr) GlobalUnlock(hMem);
        return false;
    }

    outPacket.codec = protocol::VideoCodec::Jpeg;
    outPacket.isKeyframe = true;
    outPacket.hasCsd = false;
    outPacket.timestampUs = ptsUs;
    outPacket.data.resize(sz);
    std::memcpy(outPacket.data.data(), ptr, sz);
    GlobalUnlock(hMem);
    return true;
}

} // namespace lightvr::video
