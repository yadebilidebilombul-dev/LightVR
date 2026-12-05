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

    // ---- HMD --------------------------------------------------------
    hmd_device_ = std::make_unique<lightvr::LightVRHmdDriver>();

    if (!vr::VRServerDriverHost()->TrackedDeviceAdded(
            hmd_device_->GetSerialNumber().c_str(),
            vr::TrackedDeviceClass_HMD,
            hmd_device_.get()))
    {
        DriverLog("Failed to register LightVR HMD!");
        return vr::VRInitError_Driver_Unknown;
    }

    // ---- Controller -------------------------------------------------
    // Controlled by cfg.enableControllers (driver_lightvr/enable_controllers).
    // Position comes from OpticalMoves (SHM); rotation from ESP32 (UDP 8890).
    if (cfg.enableControllers) {
        controller_device_ = std::make_unique<lightvr::LightVRControllerDriver>(
            vr::TrackedControllerRole_RightHand);

        if (!vr::VRServerDriverHost()->TrackedDeviceAdded(
                controller_device_->GetSerialNumber(),
                vr::TrackedDeviceClass_Controller,
                controller_device_.get()))
        {
            DriverLog("Failed to register LightVR Controller — continuing without it.");
            controller_device_.reset();
        }
    } else {
        DriverLog("LightVR controller disabled (enable_controllers=false in settings).");
    }

    DriverLog("LightVR driver ready (HMD + controller=%s).",
              controller_device_ ? "on" : "off");
    return vr::VRInitError_None;
}

const char *const *LightVRDeviceProvider::GetInterfaceVersions()
{
    return vr::k_InterfaceVersions;
}

bool LightVRDeviceProvider::ShouldBlockStandbyMode() { return false; }
void LightVRDeviceProvider::EnterStandby()           {}
void LightVRDeviceProvider::LeaveStandby()           {}

void LightVRDeviceProvider::RunFrame()
{
    if (hmd_device_)        hmd_device_->RunFrame();
    if (controller_device_) controller_device_->RunFrame();

    vr::VREvent_t vrevent{};
    while (vr::VRServerDriverHost()->PollNextEvent(&vrevent, sizeof(vr::VREvent_t))) {
        if (hmd_device_)        hmd_device_->ProcessEvent(vrevent);
        if (controller_device_) controller_device_->ProcessEvent(vrevent);
    }
}

void LightVRDeviceProvider::Cleanup()
{
    controller_device_.reset();
    hmd_device_.reset();
}
