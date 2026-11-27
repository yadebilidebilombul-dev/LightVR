//============ Copyright (c) Valve Corporation, All rights reserved. ============
#include "device_provider.h"

#include "driverlog.h"
#include "config/driver_config.h"

vr::EVRInitError LightVRDeviceProvider::Init(vr::IVRDriverContext *pDriverContext)
{
    VR_INIT_SERVER_DRIVER_CONTEXT(pDriverContext);

    const auto cfg = lightvr::LoadDriverConfig();
    if (!cfg.enable) {
        DriverLog("LightVR driver disabled in settings.");
        return vr::VRInitError_Driver_Failed;
    }

    hmd_device_ = std::make_unique<LightVRHmdDriver>();

    // Add as HMD first for SteamVR recognition
    if (!vr::VRServerDriverHost()->TrackedDeviceAdded(
            hmd_device_->GetSerialNumber().c_str(),
            vr::TrackedDeviceClass_HMD,
            hmd_device_.get()))
    {
        DriverLog("Failed to create LightVR HMD!");
        return vr::VRInitError_Driver_Unknown;
    }

    if (cfg.enableControllers) {
        controller_device_ = std::make_unique<LightVRControllerDriver>();
        if (!vr::VRServerDriverHost()->TrackedDeviceAdded(
                controller_device_->GetSerialNumber(),
                vr::TrackedDeviceClass_Controller,
                controller_device_.get()))
        {
            DriverLog("Failed to create LightVR Controller!");
        }
    } else {
        DriverLog("LightVR controller device disabled by default (enable_controllers=false).");
    }

    DriverLog("LightVR driver initialized (HMD ready, controllers=%s).", cfg.enableControllers ? "on" : "off");
    return vr::VRInitError_None;
}

const char *const *LightVRDeviceProvider::GetInterfaceVersions()
{
    return vr::k_InterfaceVersions;
}

bool LightVRDeviceProvider::ShouldBlockStandbyMode()
{
    return false;
}

void LightVRDeviceProvider::RunFrame()
{
    if (hmd_device_ != nullptr)
    {
        hmd_device_->RunFrame();
    }

    if (controller_device_ != nullptr)
    {
        controller_device_->RunFrame();
    }

    vr::VREvent_t vrevent{};
    while (vr::VRServerDriverHost()->PollNextEvent(&vrevent, sizeof(vr::VREvent_t)))
    {
        if (hmd_device_ != nullptr)
        {
            hmd_device_->ProcessEvent(vrevent);
        }
        if (controller_device_ != nullptr)
        {
            controller_device_->ProcessEvent(vrevent);
        }
    }
}

void LightVRDeviceProvider::EnterStandby()
{
}

void LightVRDeviceProvider::LeaveStandby()
{
}

void LightVRDeviceProvider::Cleanup()
{
    hmd_device_ = nullptr;
}
