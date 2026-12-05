//============ Copyright (c) Valve Corporation, All rights reserved. ============
#pragma once

#include <memory>

#include "hmd_device_driver.h"
#include "controller_device_driver.h"
#include "openvr_driver.h"

class LightVRDeviceProvider : public vr::IServerTrackedDeviceProvider
{
public:
    vr::EVRInitError Init(vr::IVRDriverContext *pDriverContext) override;
    const char *const *GetInterfaceVersions() override;

    void RunFrame() override;

    bool ShouldBlockStandbyMode() override;
    void EnterStandby() override;
    void LeaveStandby() override;

    void Cleanup() override;

private:
    std::unique_ptr<lightvr::LightVRHmdDriver>        hmd_device_;
    std::unique_ptr<lightvr::LightVRControllerDriver> controller_device_;
};
