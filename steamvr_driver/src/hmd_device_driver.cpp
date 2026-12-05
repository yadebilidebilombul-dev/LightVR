#include "hmd_device_driver.h"
#include "driverlog.h"
// hmd_shm_writer.h already included via hmd_device_driver.h → tracking/hmd_shm_writer.h

#include <algorithm>
#include <chrono>
#include <cstring>

namespace lightvr {

LightVRHmdDriver::~LightVRHmdDriver() {
    Deactivate();
}

vr::EVRInitError LightVRHmdDriver::Activate(vr::TrackedDeviceIndex_t unObjectId) {
    config_ = LoadDriverConfig();
    deviceIndex_ = unObjectId;
    ipdMeters_.store(config_.ipdMm * 0.001f);

    vr::PropertyContainerHandle_t props = vr::VRProperties()->TrackedDeviceToPropertyContainer(deviceIndex_);
    vr::VRProperties()->SetStringProperty(props, vr::Prop_ModelNumber_String, config_.modelNumber.c_str());
    vr::VRProperties()->SetStringProperty(props, vr::Prop_SerialNumber_String, config_.serialNumber.c_str());
    vr::VRProperties()->SetStringProperty(props, vr::Prop_RenderModelName_String, "generic_hmd");
    vr::VRProperties()->SetFloatProperty(props, vr::Prop_UserIpdMeters_Float, ipdMeters_.load());
    vr::VRProperties()->SetFloatProperty(props, vr::Prop_UserHeadToEyeDepthMeters_Float, 0.0f);
    vr::VRProperties()->SetFloatProperty(props, vr::Prop_DisplayFrequency_Float, static_cast<float>(config_.targetFps));
    vr::VRProperties()->SetFloatProperty(props, vr::Prop_SecondsFromVsyncToPhotons_Float, 0.015f);
    vr::VRProperties()->SetUint64Property(props, vr::Prop_CurrentUniverseId_Uint64, 2);
    vr::VRProperties()->SetBoolProperty(props, vr::Prop_IsOnDesktop_Bool, false);
    vr::VRProperties()->SetBoolProperty(props, vr::Prop_DisplayDebugMode_Bool, false);

    videoPipeline_ = std::make_unique<video::VideoPipeline>(config_);
    transportManager_ = std::make_unique<transport::TransportManager>(config_);

    const bool startedVideo = videoPipeline_->Start([this](video::EncodedPacket&& pkt) {
        if (transportManager_) {
            transportManager_->SendVideoPacket(pkt);
        }
    });
    if (!startedVideo) {
        DriverLog("LightVRHmdDriver: Warning - VideoPipeline failed to initialize D3D11");
    }

    transport::TransportManager::Callbacks tc;
    tc.onImu = [this](const protocol::ImuPosePayload& imu) {
        poseTracker_.UpdateImu(imu);
    };
    tc.onControl = [this](const protocol::ControlPayload& ctrl) {
        HandleControl(ctrl);
    };
    tc.onStreamReconfigure = [this](
        uint32_t streamW,
        uint32_t streamH,
        uint32_t fps,
        uint32_t bitrateKbps,
        uint8_t clientCodecMask,
        protocol::TransportKind /*activeTransport*/) {
        if (videoPipeline_) {
            videoPipeline_->ConfigureStream(streamW, streamH, fps, bitrateKbps, clientCodecMask);
            if (transportManager_) {
                transportManager_->SetActiveCodec(videoPipeline_->ActiveCodec());
            }
        }
    };
    tc.onIdrRequested = [this]() {
        if (videoPipeline_) {
            videoPipeline_->RequestIdr();
        }
    };

    const bool h264Ready = videoPipeline_ && (config_.preferCodec != CodecPreference::Jpeg);
    const bool nvencReady = videoPipeline_ && videoPipeline_->IsH264HardwareReady();
    transportManager_->Start(std::move(tc), nvencReady, h264Ready);

    active_.store(true);
    lastVsyncTime_ = std::chrono::steady_clock::now();
    hmdShmWriter_.Open();
    poseThread_ = std::thread(&LightVRHmdDriver::PoseLoop, this);

    DriverLog("LightVRHmdDriver: Activated (%ux%u @ %ufps, scale=%.2f, ipd=%.1fmm, controllers=%d)",
              config_.windowWidth, config_.windowHeight, config_.targetFps,
              config_.renderScale, config_.ipdMm, config_.enableControllers ? 1 : 0);
    return vr::VRInitError_None;
}

void LightVRHmdDriver::Deactivate() {
    active_.store(false);
    if (poseThread_.joinable()) {
        poseThread_.join();
    }
    hmdShmWriter_.Close();
    if (transportManager_) {
        transportManager_->Stop();
        transportManager_.reset();
    }
    if (videoPipeline_) {
        videoPipeline_->Stop();
        videoPipeline_.reset();
    }
    deviceIndex_ = vr::k_unTrackedDeviceIndexInvalid;
}

void LightVRHmdDriver::EnterStandby() {
    DriverLog("LightVRHmdDriver: EnterStandby");
}

void LightVRHmdDriver::ProcessEvent(const vr::VREvent_t& vrEvent) {
    if (vrEvent.eventType == vr::VREvent_SeatedZeroPoseReset ||
        vrEvent.eventType == vr::VREvent_StandingZeroPoseReset) {
        // SteamVR already updates its own seated/standing zero pose from the current HMD pose;
        // calling poseTracker_.Recenter() here would double-apply the yaw offset.
        DriverLog("LightVRHmdDriver: SteamVR seated/standing zero pose reset observed");
    }
}

void* LightVRHmdDriver::GetComponent(const char* pchComponentNameAndVersion) {
    if (!pchComponentNameAndVersion) return nullptr;
    if (std::strcmp(pchComponentNameAndVersion, vr::IVRDisplayComponent_Version) == 0) {
        return static_cast<vr::IVRDisplayComponent*>(this);
    }
    if (std::strcmp(pchComponentNameAndVersion, vr::IVRVirtualDisplay_Version) == 0) {
        return static_cast<vr::IVRVirtualDisplay*>(this);
    }
    return nullptr;
}

void LightVRHmdDriver::DebugRequest(const char* pchRequest, char* pchResponseBuffer, uint32_t unResponseBufferSize) {
    if (unResponseBufferSize > 0 && pchResponseBuffer) {
        pchResponseBuffer[0] = '\0';
    }
    if (pchRequest && std::strcmp(pchRequest, "recenter") == 0) {
        poseTracker_.Recenter();
    }
}

void LightVRHmdDriver::HandleControl(const protocol::ControlPayload& ctrl) {
    const auto action = static_cast<protocol::ControlAction>(ctrl.action);
    switch (action) {
        case protocol::ControlAction::Recenter:
            poseTracker_.Recenter();
            DriverLog("LightVRHmdDriver: Recenter executed");
            break;
        case protocol::ControlAction::SetIpd: {
            const float ipdMm = std::clamp(ctrl.f0, 50.0f, 80.0f);
            const float meters = ipdMm * 0.001f;
            ipdMeters_.store(meters);
            if (deviceIndex_ != vr::k_unTrackedDeviceIndexInvalid) {
                vr::PropertyContainerHandle_t props = vr::VRProperties()->TrackedDeviceToPropertyContainer(deviceIndex_);
                vr::VRProperties()->SetFloatProperty(props, vr::Prop_UserIpdMeters_Float, meters);
            }
            DriverLog("LightVRHmdDriver: IPD updated to %.1fmm", ipdMm);
            break;
        }
        case protocol::ControlAction::PreferCodec:
            if (videoPipeline_) {
                uint8_t mask = (ctrl.u0 == static_cast<uint32_t>(protocol::VideoCodec::Jpeg))
                    ? protocol::kCodecMaskJpeg
                    : (protocol::kCodecMaskH264 | protocol::kCodecMaskJpeg);
                videoPipeline_->ConfigureStream(
                    videoPipeline_->StreamWidth(),
                    videoPipeline_->StreamHeight(),
                    config_.targetFps,
                    (transportManager_ && (transportManager_->ActiveTransport() == protocol::TransportKind::UsbNcm ||
                                           transportManager_->ActiveTransport() == protocol::TransportKind::UsbAdb))
                        ? config_.usbBitrateKbps
                        : config_.wifiBitrateKbps,
                    mask);
            }
            break;
        default:
            break;
    }
}

vr::DriverPose_t LightVRHmdDriver::GetPose() {
    const PoseSnapshot snap = poseTracker_.GetPose();
    vr::DriverPose_t pose{};
    pose.qWorldFromDriverRotation = {1.0, 0.0, 0.0, 0.0};
    pose.qDriverFromHeadRotation = {1.0, 0.0, 0.0, 0.0};
    pose.qRotation = {snap.orientation.w, snap.orientation.x, snap.orientation.y, snap.orientation.z};
    pose.vecPosition[0] = snap.position[0];
    pose.vecPosition[1] = snap.position[1];
    pose.vecPosition[2] = snap.position[2];
    pose.vecAngularVelocity[0] = snap.angularVelocity[0];
    pose.vecAngularVelocity[1] = snap.angularVelocity[1];
    pose.vecAngularVelocity[2] = snap.angularVelocity[2];
    pose.poseIsValid = true;
    pose.deviceIsConnected = true;
    pose.result = vr::TrackingResult_Running_OK;
    pose.shouldApplyHeadModel = config_.headModel;
    pose.poseTimeOffset = 0.0;
    return pose;
}

void LightVRHmdDriver::PoseLoop() {
    while (active_.load()) {
        if (deviceIndex_ != vr::k_unTrackedDeviceIndexInvalid) {
            const vr::DriverPose_t pose = GetPose();
            vr::VRServerDriverHost()->TrackedDevicePoseUpdated(deviceIndex_, pose, sizeof(pose));
            // Publish to debug SHM so external tools can visualise
            hmdShmWriter_.Write(
                static_cast<float>(pose.vecPosition[0]),
                static_cast<float>(pose.vecPosition[1]),
                static_cast<float>(pose.vecPosition[2]),
                static_cast<float>(pose.qRotation.w),
                static_cast<float>(pose.qRotation.x),
                static_cast<float>(pose.qRotation.y),
                static_cast<float>(pose.qRotation.z));
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(4));
    }
}

void LightVRHmdDriver::RunFrame() {
    // PoseLoop drives continuous 250 Hz updates independently of compositor RunFrame cadence.
}

void LightVRHmdDriver::GetWindowBounds(int32_t* pnX, int32_t* pnY, uint32_t* pnWidth, uint32_t* pnHeight) {
    *pnX = config_.windowX;
    *pnY = config_.windowY;
    *pnWidth = config_.windowWidth;
    *pnHeight = config_.windowHeight;
}

bool LightVRHmdDriver::IsDisplayOnDesktop() {
    return false;
}

bool LightVRHmdDriver::IsDisplayRealDisplay() {
    return false;
}

void LightVRHmdDriver::GetRecommendedRenderTargetSize(uint32_t* pnWidth, uint32_t* pnHeight) {
    *pnWidth = config_.renderWidth;
    *pnHeight = config_.renderHeight;
}

void LightVRHmdDriver::GetEyeOutputViewport(vr::EVREye eEye, uint32_t* pnX, uint32_t* pnY, uint32_t* pnWidth, uint32_t* pnHeight) {
    *pnY = 0;
    *pnWidth = config_.windowWidth / 2;
    *pnHeight = config_.windowHeight;
    *pnX = (eEye == vr::Eye_Left) ? 0 : (config_.windowWidth / 2);
}

void LightVRHmdDriver::GetProjectionRaw(vr::EVREye eEye, float* pfLeft, float* pfRight, float* pfTop, float* pfBottom) {
    const float aspectV = static_cast<float>(config_.windowHeight) / static_cast<float>(config_.windowWidth / 2);
    const float eyeShift = (eEye == vr::Eye_Left) ? -0.08f : 0.08f;
    *pfLeft = -1.0f + eyeShift;
    *pfRight = 1.0f + eyeShift;
    *pfTop = -aspectV;
    *pfBottom = aspectV;
}

vr::DistortionCoordinates_t LightVRHmdDriver::ComputeDistortion(vr::EVREye /*eEye*/, float fU, float fV) {
    vr::DistortionCoordinates_t coords{};
    coords.rfRed[0] = fU;
    coords.rfRed[1] = fV;
    coords.rfGreen[0] = fU;
    coords.rfGreen[1] = fV;
    coords.rfBlue[0] = fU;
    coords.rfBlue[1] = fV;
    return coords;
}

bool LightVRHmdDriver::ComputeInverseDistortion(vr::HmdVector2_t* pResult, vr::EVREye /*eEye*/, uint32_t /*unChannel*/, float fU, float fV) {
    if (!pResult) return false;
    pResult->v[0] = fU;
    pResult->v[1] = fV;
    return true;
}

void LightVRHmdDriver::Present(const vr::PresentInfo_t* pPresentInfo, uint32_t /*unPresentInfoSize*/) {
    if (!active_.load() || !pPresentInfo) return;
    presentCounter_.fetch_add(1);
    lastVsyncTime_ = std::chrono::steady_clock::now();

    if (videoPipeline_ && pPresentInfo->backbufferTextureHandle != 0) {
        const uint64_t ptsUs = transport::NowUs();
        HANDLE texHandle = reinterpret_cast<HANDLE>(static_cast<uintptr_t>(pPresentInfo->backbufferTextureHandle));
        videoPipeline_->SubmitSharedTexture(texHandle, ptsUs);
    }
}

void LightVRHmdDriver::WaitForPresent() {
    const auto framePeriod = std::chrono::microseconds(1000000 / std::max<uint32_t>(30, config_.targetFps));
    const auto elapsed = std::chrono::steady_clock::now() - lastVsyncTime_;
    if (elapsed < framePeriod) {
        std::this_thread::sleep_for(framePeriod - elapsed);
    }
}

bool LightVRHmdDriver::GetTimeSinceLastVsync(float* pfSecondsSinceLastVsync, uint64_t* pulFrameCounter) {
    const auto elapsed = std::chrono::duration<float>(std::chrono::steady_clock::now() - lastVsyncTime_).count();
    if (pfSecondsSinceLastVsync) *pfSecondsSinceLastVsync = elapsed;
    if (pulFrameCounter) *pulFrameCounter = presentCounter_.load();
    return true;
}

} // namespace lightvr
