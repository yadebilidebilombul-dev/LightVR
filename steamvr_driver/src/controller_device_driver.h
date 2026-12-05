#pragma once
// ============================================================
// LightVRControllerDriver — 6DoF controller for SteamVR
//
// Position source : OpticalMoves via Named Shared Memory
//                   (ball XYZ in camera space → OpenVR space)
// Rotation source : ESP32 IMU via binary UDP (port 8890)
//                   Falls back to identity quaternion if
//                   ESP32 not connected.
//
// Together: 3DoF position (camera) + 3DoF rotation (IMU) = 6DoF
// ============================================================
#pragma once

#include <atomic>
#include <memory>
#include <string>
#include <thread>

#include "openvr_driver.h"
#include "tracking/ball_shm_reader.h"
#include "tracking/esp32_imu_receiver.h"

namespace lightvr {

class LightVRControllerDriver : public vr::ITrackedDeviceServerDriver {
public:
    // hand: vr::TrackedControllerRole_RightHand or _LeftHand
    explicit LightVRControllerDriver(
        vr::ETrackedControllerRole hand = vr::TrackedControllerRole_RightHand);
    virtual ~LightVRControllerDriver();

    // ITrackedDeviceServerDriver
    vr::EVRInitError Activate(uint32_t unObjectId) override;
    void             Deactivate() override;
    void             EnterStandby() override {}
    void*            GetComponent(const char* pchComponentNameAndVersion) override { return nullptr; }
    void             DebugRequest(const char*, char* buf, uint32_t sz) override { if (sz) buf[0] = 0; }
    vr::DriverPose_t GetPose() override;

    // Called from DeviceProvider::RunFrame().
    void RunFrame() {}
    void ProcessEvent(const vr::VREvent_t&) {}

    const char* GetSerialNumber() const { return serial_.c_str(); }

private:
    void PoseLoop();
    vr::DriverPose_t BuildPose();

    // --- identity ---
    vr::ETrackedControllerRole hand_;
    std::string serial_;

    // --- SteamVR device handle ---
    std::atomic<uint32_t> device_index_{vr::k_unTrackedDeviceIndexInvalid};
    std::atomic<bool>     active_{false};

    // --- SteamVR Input components (IVRDriverInput) ---
    vr::VRInputComponentHandle_t button_a_handle_         = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t button_b_handle_         = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t button_x_handle_         = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t button_y_handle_         = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t button_system_handle_    = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t trigger_value_handle_    = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t trigger_click_handle_    = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t trigger_touch_handle_    = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t grip_value_handle_       = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t grip_click_handle_       = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t grip_touch_handle_       = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t joystick_x_handle_       = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t joystick_y_handle_       = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t joystick_click_handle_   = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t joystick_touch_handle_   = vr::k_ulInvalidInputComponentHandle;
    vr::VRInputComponentHandle_t haptic_handle_           = vr::k_ulInvalidInputComponentHandle;

    // --- tracking sources ---
    tracking::BallShmReader   ball_reader_;
    tracking::Esp32ImuReceiver imu_receiver_;

    // --- pose pump thread ---
    std::thread pose_thread_;

    // --- camera-to-world offset (metres) --------------------------------
    // The camera is rigidly mounted somewhere in the room.
    // These values shift the ball position from camera origin to
    // driver/world origin so it lines up with the HMD tracking.
    // TODO: expose via driver settings / runtime calibration.
    static constexpr float kCamOffsetX = 0.f;
    static constexpr float kCamOffsetY = 0.f;
    static constexpr float kCamOffsetZ = 0.f;
};

} // namespace lightvr
