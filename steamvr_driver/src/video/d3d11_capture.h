#pragma once

#include <windows.h>
#include <d3d11.h>
#include <dxgi1_2.h>
#include <wrl/client.h>

#include <cstdint>
#include <mutex>
#include <unordered_map>

namespace lightvr::video {

// Manages the D3D11 device used for zero-CPU SteamVR shared texture capture and encoding.
class D3D11Capture {
public:
    D3D11Capture() = default;
    ~D3D11Capture();

    bool Initialize();
    void Shutdown();

    // Copies SteamVR's shared backbuffer into an internal double-buffered GPU texture.
    // Returns false if handle is invalid or keyed mutex times out.
    bool CaptureSharedTexture(HANDLE sharedHandle, uint32_t& outWidth, uint32_t& outHeight);

    // Returns the latest captured texture for the encode thread along with its dimensions.
    Microsoft::WRL::ComPtr<ID3D11Texture2D> AcquireReadTexture(uint32_t& outWidth, uint32_t& outHeight);

    ID3D11Device* Device() const { return device_.Get(); }
    ID3D11DeviceContext* Context() const { return context_.Get(); }
    std::mutex* ContextMutex() { return &contextMutex_; }

private:
    bool CreateDeviceOnAdapter(UINT adapterIndex);
    Microsoft::WRL::ComPtr<ID3D11Texture2D> OpenOrGetCachedShared(HANDLE handle);

    Microsoft::WRL::ComPtr<ID3D11Device> device_;
    Microsoft::WRL::ComPtr<ID3D11DeviceContext> context_;
    std::mutex contextMutex_;

    std::unordered_map<uintptr_t, Microsoft::WRL::ComPtr<ID3D11Texture2D>> sharedCache_;

    std::mutex slotMutex_;
    Microsoft::WRL::ComPtr<ID3D11Texture2D> captureTextures_[2];
    DXGI_FORMAT captureFormat_ = DXGI_FORMAT_UNKNOWN;
    uint32_t captureWidth_ = 0;
    uint32_t captureHeight_ = 0;
    int readIndex_ = 0;
    int writeIndex_ = 1;
};

} // namespace lightvr::video
