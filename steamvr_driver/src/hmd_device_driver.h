#pragma once

#include "config/driver_config.h"
#include "hmd/pose_tracker.h"
#include "transport/transport_manager.h"
#include "video/video_pipeline.h"

#include <openvr_driver.h>

#include <atomic>
#include <memory>
#include <thread>

#include "tracking/hmd_shm_writer.h"

namespace lightvr {

// Refactored SteamVR HMD driver composing PoseTracker, VideoPipeline, and TransportManager.
class LightVRHmdDriver final : public vr::ITrackedDeviceServerDriver,
                               public vr::IVRDisplayComponent,
                               public vr::IVRVirtualDisplay {
public:
    LightVRHmdDriver() = default;
    ~LightVRHmdDriver();

    const std::string& GetSerialNumber() const { return serialNumber_; }
    const std::string& SerialNumber() const { return serialNumber_; }
    void ProcessEvent(const vr::VREvent_t& vrEvent);

    // vr::ITrackedDeviceServerDriver
    vr::EVRInitError Activate(vr::TrackedDeviceIndex_t unObjectId) override;
    void Deactivate() override;
    void EnterStandby() override;
    void* GetComponent(const char* pchComponentNameAndVersion) override;
    void DebugRequest(const char* pchRequest, char* pchResponseBuffer, uint32_t unResponseBufferSize) override;
    vr::DriverPose_t GetPose() override;

    // vr::IVRDisplayComponent
    void GetWindowBounds(int32_t* pnX, int32_t* pnY, uint32_t* pnWidth, uint32_t* pnHeight) override;
    bool IsDisplayOnDesktop() override;
    bool IsDisplayRealDisplay() override;
    void GetRecommendedRenderTargetSize(uint32_t* pnWidth, uint32_t* pnHeight) override;
    void GetEyeOutputViewport(vr::EVREye eEye, uint32_t* pnX, uint32_t* pnY, uint32_t* pnWidth, uint32_t* pnHeight) override;
    void GetProjectionRaw(vr::EVREye eEye, float* pfLeft, float* pfRight, float* pfTop, float* pfBottom) override;
    vr::DistortionCoordinates_t ComputeDistortion(vr::EVREye eEye, float fU, float fV) override;
    bool ComputeInverseDistortion(vr::HmdVector2_t* pResult, vr::EVREye eEye, uint32_t unChannel, float fU, float fV) override;

    // vr::IVRVirtualDisplay
    void Present(const vr::PresentInfo_t* pPresentInfo, uint32_t unPresentInfoSize) override;
    void WaitForPresent() override;
    bool GetTimeSinceLastVsync(float* pfSecondsSinceLastVsync, uint64_t* pulFrameCounter) override;

    void RunFrame();

private:
    void PoseLoop();
    void HandleControl(const protocol::ControlPayload& ctrl);

    DriverConfig config_{LoadDriverConfig()};
    std::string serialNumber_{config_.serialNumber};
    PoseTracker poseTracker_{};
    std::unique_ptr<video::VideoPipeline> videoPipeline_;
    std::unique_ptr<transport::TransportManager> transportManager_;

    vr::TrackedDeviceIndex_t deviceIndex_ = vr::k_unTrackedDeviceIndexInvalid;
    std::atomic<bool> active_{false};
    std::atomic<float> ipdMeters_{0.063f};

    std::atomic<uint64_t> presentCounter_{0};
    std::chrono::steady_clock::time_point lastVsyncTime_{std::chrono::steady_clock::now()};
    std::thread poseThread_;

    // Debug: expose HMD pose to external tools via shared memory
    HmdShmWriter hmdShmWriter_;
};

} // namespace lightvr

using LightVRHmdDriver = lightvr::LightVRHmdDriver;
