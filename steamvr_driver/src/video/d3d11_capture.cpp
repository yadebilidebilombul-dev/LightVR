#include "d3d11_capture.h"
#include "driverlog.h"

#include <algorithm>

namespace lightvr::video {

namespace {

DXGI_FORMAT StripSrgb(DXGI_FORMAT fmt) {
    switch (fmt) {
        case DXGI_FORMAT_R8G8B8A8_UNORM_SRGB: return DXGI_FORMAT_R8G8B8A8_UNORM;
        case DXGI_FORMAT_B8G8R8A8_UNORM_SRGB: return DXGI_FORMAT_B8G8R8A8_UNORM;
        default: return fmt;
    }
}

} // namespace

D3D11Capture::~D3D11Capture() {
    Shutdown();
}

bool D3D11Capture::CreateDeviceOnAdapter(UINT adapterIndex) {
    Microsoft::WRL::ComPtr<IDXGIFactory1> factory;
    if (FAILED(CreateDXGIFactory1(IID_PPV_ARGS(&factory)))) {
        return false;
    }

    Microsoft::WRL::ComPtr<IDXGIAdapter1> adapter;
    if (adapterIndex != UINT_MAX) {
        if (FAILED(factory->EnumAdapters1(adapterIndex, &adapter))) {
            return false;
        }
    }

    const D3D_FEATURE_LEVEL levels[] = {
        D3D_FEATURE_LEVEL_11_1,
        D3D_FEATURE_LEVEL_11_0,
    };

    const UINT flags = D3D11_CREATE_DEVICE_VIDEO_SUPPORT | D3D11_CREATE_DEVICE_BGRA_SUPPORT;
    D3D_FEATURE_LEVEL chosen{};
    HRESULT hr = D3D11CreateDevice(
        adapter.Get(),
        adapter ? D3D_DRIVER_TYPE_UNKNOWN : D3D_DRIVER_TYPE_HARDWARE,
        nullptr,
        flags,
        levels,
        static_cast<UINT>(std::size(levels)),
        D3D11_SDK_VERSION,
        &device_,
        &chosen,
        &context_);

    if (FAILED(hr)) {
        DriverLog("D3D11Capture: D3D11CreateDevice failed (adapter=%u, hr=0x%08lx)", adapterIndex, hr);
        return false;
    }

    Microsoft::WRL::ComPtr<ID3D10Multithread> mt;
    if (SUCCEEDED(device_.As(&mt)) && mt) {
        mt->SetMultithreadProtected(TRUE);
    }

    return true;
}

bool D3D11Capture::Initialize() {
    Shutdown();
    // Try discrete NVIDIA adapter first if multi-GPU, else default adapter 0
    Microsoft::WRL::ComPtr<IDXGIFactory1> factory;
    if (SUCCEEDED(CreateDXGIFactory1(IID_PPV_ARGS(&factory)))) {
        Microsoft::WRL::ComPtr<IDXGIAdapter1> adapter;
        for (UINT idx = 0; factory->EnumAdapters1(idx, &adapter) != DXGI_ERROR_NOT_FOUND; ++idx) {
            DXGI_ADAPTER_DESC1 desc{};
            if (SUCCEEDED(adapter->GetDesc1(&desc))) {
                if ((desc.Flags & DXGI_ADAPTER_FLAG_SOFTWARE) == 0 && desc.VendorId == 0x10DE) {
                    if (CreateDeviceOnAdapter(idx)) {
                        DriverLog("D3D11Capture: Using NVIDIA DXGI adapter %u", idx);
                        return true;
                    }
                }
            }
            adapter.Reset();
        }
    }

    if (CreateDeviceOnAdapter(UINT_MAX)) {
        DriverLog("D3D11Capture: Using default hardware DXGI adapter");
        return true;
    }
    return false;
}

void D3D11Capture::Shutdown() {
    std::lock_guard<std::mutex> lock(contextMutex_);
    std::lock_guard<std::mutex> slotLock(slotMutex_);
    sharedCache_.clear();
    captureTextures_[0].Reset();
    captureTextures_[1].Reset();
    context_.Reset();
    device_.Reset();
    captureFormat_ = DXGI_FORMAT_UNKNOWN;
    captureWidth_ = 0;
    captureHeight_ = 0;
}

Microsoft::WRL::ComPtr<ID3D11Texture2D> D3D11Capture::OpenOrGetCachedShared(HANDLE handle) {
    const uintptr_t key = reinterpret_cast<uintptr_t>(handle);
    auto it = sharedCache_.find(key);
    if (it != sharedCache_.end()) {
        return it->second;
    }

    if (sharedCache_.size() >= 16) {
        sharedCache_.clear();
    }

    Microsoft::WRL::ComPtr<ID3D11Texture2D> tex;
    HRESULT hr = device_->OpenSharedResource(handle, IID_PPV_ARGS(&tex));
    if (FAILED(hr) || !tex) {
        return nullptr;
    }
    sharedCache_.emplace(key, tex);
    return tex;
}

bool D3D11Capture::CaptureSharedTexture(HANDLE sharedHandle, uint32_t& outWidth, uint32_t& outHeight) {
    if (!device_ || !context_ || !sharedHandle) return false;

    Microsoft::WRL::ComPtr<ID3D11Texture2D> srcTex;
    {
        std::lock_guard<std::mutex> lock(contextMutex_);
        srcTex = OpenOrGetCachedShared(sharedHandle);
    }
    if (!srcTex) return false;

    D3D11_TEXTURE2D_DESC srcDesc{};
    srcTex->GetDesc(&srcDesc);
    if (srcDesc.Width == 0 || srcDesc.Height == 0) return false;

    const DXGI_FORMAT targetFmt = StripSrgb(srcDesc.Format);

    Microsoft::WRL::ComPtr<ID3D11Texture2D> dstTex;
    int writeSlot = 0;
    {
        std::lock_guard<std::mutex> slotLock(slotMutex_);
        if (!captureTextures_[0] || !captureTextures_[1] ||
            captureWidth_ != srcDesc.Width || captureHeight_ != srcDesc.Height ||
            captureFormat_ != targetFmt) {
            D3D11_TEXTURE2D_DESC dstDesc{};
            dstDesc.Width = srcDesc.Width;
            dstDesc.Height = srcDesc.Height;
            dstDesc.MipLevels = 1;
            dstDesc.ArraySize = 1;
            dstDesc.Format = targetFmt;
            dstDesc.SampleDesc.Count = 1;
            dstDesc.Usage = D3D11_USAGE_DEFAULT;
            dstDesc.BindFlags = D3D11_BIND_SHADER_RESOURCE | D3D11_BIND_RENDER_TARGET;

            for (int i = 0; i < 2; ++i) {
                captureTextures_[i].Reset();
                if (FAILED(device_->CreateTexture2D(&dstDesc, nullptr, &captureTextures_[i]))) {
                    DriverLog("D3D11Capture: Failed creating ping-pong capture texture %ux%u fmt=%d",
                              srcDesc.Width, srcDesc.Height, static_cast<int>(targetFmt));
                    return false;
                }
            }
            captureWidth_ = srcDesc.Width;
            captureHeight_ = srcDesc.Height;
            captureFormat_ = targetFmt;
            readIndex_ = 0;
            writeIndex_ = 1;
        }
        writeSlot = writeIndex_;
        dstTex = captureTextures_[writeSlot];
    }

    Microsoft::WRL::ComPtr<IDXGIKeyedMutex> keyedMutex;
    const bool hasKeyedMutex = SUCCEEDED(srcTex.As(&keyedMutex)) && keyedMutex;
    if (hasKeyedMutex) {
        HRESULT hrSync = keyedMutex->AcquireSync(0, 10);
        if (FAILED(hrSync) || hrSync == WAIT_TIMEOUT || hrSync == WAIT_ABANDONED) {
            return false;
        }
    }

    {
        std::lock_guard<std::mutex> lock(contextMutex_);
        context_->CopySubresourceRegion(dstTex.Get(), 0, 0, 0, 0, srcTex.Get(), 0, nullptr);
        context_->Flush();
    }

    if (hasKeyedMutex) {
        keyedMutex->ReleaseSync(0);
    }

    {
        std::lock_guard<std::mutex> slotLock(slotMutex_);
        readIndex_ = writeSlot;
        writeIndex_ = 1 - writeSlot;
        outWidth = captureWidth_;
        outHeight = captureHeight_;
    }
    return true;
}

Microsoft::WRL::ComPtr<ID3D11Texture2D> D3D11Capture::AcquireReadTexture(uint32_t& outWidth, uint32_t& outHeight) {
    std::lock_guard<std::mutex> slotLock(slotMutex_);
    outWidth = captureWidth_;
    outHeight = captureHeight_;
    return captureTextures_[readIndex_];
}

} // namespace lightvr::video
