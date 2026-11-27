//============ Copyright (c) Valve Corporation, All rights reserved. ============
#pragma once

// Ensure winsock2 is included before any Windows headers to avoid winsock.h conflicts
#include <winsock2.h>
#include <ws2tcpip.h>
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>

#include <atomic>
#include <memory>
#include <string>
#include <thread>
#include <mutex>
#include <chrono>

#include "openvr_driver.h"

class LightVRControllerDriver : public vr::ITrackedDeviceServerDriver
{
public:
    LightVRControllerDriver();
    ~LightVRControllerDriver();

    vr::EVRInitError Activate(uint32_t unObjectId) override;
    void Deactivate() override;
    const char *GetSerialNumber();
    void *GetComponent(const char *pchComponentNameAndVersion) override;
    void DebugRequest(const char *pchRequest, char *pchResponseBuffer, uint32_t unResponseBufferSize) override;
    vr::DriverPose_t GetPose() override;
    void RunFrame();
    void ProcessEvent(const vr::VREvent_t &vrevent);
    void EnterStandby() override;

private:
    std::string serial_number_;
    std::atomic<bool> is_active_{false};
    std::atomic<uint32_t> device_index_{vr::k_unTrackedDeviceIndexInvalid};
    
    // UDP server for receiving controller data from Python
    std::thread udp_server_thread_;
    std::atomic<bool> udp_server_running_{false};
    void StartUdpServer();
    void StopUdpServer();
    
    // Latest controller data from UDP (thread-safe access)
    struct ControllerData {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
        float qw = 1.0f;
        float qx = 0.0f;
        float qy = 0.0f;
        float qz = 0.0f;
        bool button = false;
        bool valid = false;
        std::chrono::steady_clock::time_point timestamp;
    };
    ControllerData controller_data_;
    std::mutex controller_data_mutex_;
    
    // Pose update thread
    std::thread pose_thread_;
    void PoseUpdateThread();
    
    // Input handling
    vr::VRInputComponentHandle_t button_handle_ = vr::k_ulInvalidInputComponentHandle;
    bool current_button_state_ = false;
};
