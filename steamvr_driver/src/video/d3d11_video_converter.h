#pragma once

#include <d3d11.h>
#include <wrl/client.h>

#include <cstdint>
#include <mutex>
#include <unordered_map>

namespace lightvr::video {

// Reusable GPU-only scaler and color-space converter using ID3D11VideoProcessor.
class D3D11VideoConverter {
public:
    bool Initialize(
        ID3D11Device* device,
        ID3D11DeviceContext* context,
        std::mutex* contextMutex,
        uint32_t srcWidth,
        uint32_t srcHeight,
        uint32_t dstWidth,
        uint32_t dstHeight);

    void Shutdown();

    // Converts srcTex into dstTex (e.g. DXGI_FORMAT_NV12 or DXGI_FORMAT_B8G8R8A8_UNORM) on GPU.
    bool Convert(ID3D11Texture2D* srcTex, ID3D11Texture2D* dstTex);

private:
    bool EnsureEnumerator(uint32_t srcW, uint32_t srcH);

    ID3D11Device* device_ = nullptr;
    ID3D11DeviceContext* context_ = nullptr;
    std::mutex* contextMutex_ = nullptr;

    Microsoft::WRL::ComPtr<ID3D11VideoDevice> videoDevice_;
    Microsoft::WRL::ComPtr<ID3D11VideoContext> videoContext_;
    Microsoft::WRL::ComPtr<ID3D11VideoProcessorEnumerator> vpEnum_;
    Microsoft::WRL::ComPtr<ID3D11VideoProcessor> vp_;

    uint32_t srcWidth_ = 0;
    uint32_t srcHeight_ = 0;
    uint32_t dstWidth_ = 0;
    uint32_t dstHeight_ = 0;

    std::unordered_map<ID3D11Texture2D*, Microsoft::WRL::ComPtr<ID3D11VideoProcessorInputView>> inViews_;
    std::unordered_map<ID3D11Texture2D*, Microsoft::WRL::ComPtr<ID3D11VideoProcessorOutputView>> outViews_;
};

} // namespace lightvr::video
