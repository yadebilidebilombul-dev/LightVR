#include "controller_device_driver.h"
#include "driverlog.h"
#include "config/driver_config.h"

#include <chrono>
#include <cmath>
#include <cstring>

namespace lightvr {

// ============================================================
// Construction
// ============================================================

LightVRControllerDriver::LightVRControllerDriver(vr::ETrackedControllerRole hand)
    : hand_(hand)
    , imu_receiver_(lightvr::kEsp32DefaultPort, /*staleness_ms*/ 500u)
{
    char buf[128]{};
    vr::VRSettings()->GetString("driver_lightvr", "controller_serial_number",
                                buf, sizeof(buf));
    serial_ = (buf[0] != '\0') ? buf : "LightVR-CTRL-0001";

    DriverLog("LightVRControllerDriver: hand=%s serial=%s",
              (hand == vr::TrackedControllerRole_RightHand) ? "Right" : "Left",
              serial_.c_str());
}

LightVRControllerDriver::~LightVRControllerDriver() {
    Deactivate();
}

// ============================================================
// Activate / Deactivate
// ============================================================

vr::EVRInitError LightVRControllerDriver::Activate(uint32_t unObjectId) {
    device_index_.store(unObjectId);
    active_.store(true);

    // ---- SteamVR device properties ----
    vr::PropertyContainerHandle_t props =
        vr::VRProperties()->TrackedDeviceToPropertyContainer(unObjectId);

    const char* renderModel = (hand_ == vr::TrackedControllerRole_LeftHand)
        ? "oculus_quest2_controller_left"
        : "oculus_quest2_controller_right";

    vr::VRProperties()->SetStringProperty(props, vr::Prop_ModelNumber_String,         "LightVR-Controller");
    vr::VRProperties()->SetStringProperty(props, vr::Prop_RenderModelName_String,     renderModel);
    vr::VRProperties()->SetStringProperty(props, vr::Prop_ManufacturerName_String,    "LightVR");
    vr::VRProperties()->SetStringProperty(props, vr::Prop_TrackingSystemName_String,  "LightVR");
    vr::VRProperties()->SetStringProperty(props, vr::Prop_SerialNumber_String,        serial_.c_str());
    vr::VRProperties()->SetStringProperty(props, vr::Prop_RegisteredDeviceType_String,"lightvr/controller");
    vr::VRProperties()->SetStringProperty(props, vr::Prop_ControllerType_String,      "lightvr_controller");
    vr::VRProperties()->SetStringProperty(props, vr::Prop_InputProfilePath_String,    "{lightvr}/input/lightvr_controller_profile.json");
    vr::VRProperties()->SetStringProperty(props, vr::Prop_DriverVersion_String,       "0.2.0");

    vr::VRProperties()->SetUint64Property(props, vr::Prop_CurrentUniverseId_Uint64,   2);
    vr::VRProperties()->SetInt32Property(props, vr::Prop_DeviceClass_Int32,
                                         vr::TrackedDeviceClass_Controller);
    vr::VRProperties()->SetInt32Property(props, vr::Prop_ControllerRoleHint_Int32,
                                         static_cast<int32_t>(hand_));

    vr::VRProperties()->SetBoolProperty(props, vr::Prop_DeviceProvidesBatteryStatus_Bool, false);
    vr::VRProperties()->SetBoolProperty(props, vr::Prop_DeviceCanPowerOff_Bool,           false);
    vr::VRProperties()->SetBoolProperty(props, vr::Prop_DeviceIsWireless_Bool,            true);
    vr::VRProperties()->SetBoolProperty(props, vr::Prop_HasControllerComponent_Bool,      true);

    // Legacy games read ulButtonPressed bitmask — advertise standard VR controller buttons.
    const uint64_t supportedButtons =
        (1ull << vr::k_EButton_System) |
        (1ull << vr::k_EButton_ApplicationMenu) |
        (1ull << vr::k_EButton_Grip) |
        (1ull << vr::k_EButton_A) |
        (1ull << vr::k_EButton_SteamVR_Touchpad) |
        (1ull << vr::k_EButton_SteamVR_Trigger);
    vr::VRProperties()->SetUint64Property(props, vr::Prop_SupportedButtons_Uint64, supportedButtons);

    // ---- SteamVR Input components (IVRDriverInput) ----
    // Paths must match resources/input/lightvr_controller_profile.json.
    if (vr::IVRDriverInput* drvInput = vr::VRDriverInput()) {
        drvInput->CreateBooleanComponent(props, "/input/a/click",      &button_a_handle_);
        drvInput->CreateBooleanComponent(props, "/input/b/click",      &button_b_handle_);
        drvInput->CreateBooleanComponent(props, "/input/x/click",      &button_x_handle_);
        drvInput->CreateBooleanComponent(props, "/input/y/click",      &button_y_handle_);
        drvInput->CreateBooleanComponent(props, "/input/system/click", &button_system_handle_);

        drvInput->CreateScalarComponent(props, "/input/trigger/value", &trigger_value_handle_,
                                        vr::VRScalarType_Absolute, vr::VRScalarUnits_NormalizedOneSided);
        drvInput->CreateBooleanComponent(props, "/input/trigger/click", &trigger_click_handle_);
        drvInput->CreateBooleanComponent(props, "/input/trigger/touch", &trigger_touch_handle_);

        drvInput->CreateScalarComponent(props, "/input/grip/value", &grip_value_handle_,
                                        vr::VRScalarType_Absolute, vr::VRScalarUnits_NormalizedOneSided);
        drvInput->CreateBooleanComponent(props, "/input/grip/click", &grip_click_handle_);
        drvInput->CreateBooleanComponent(props, "/input/grip/touch", &grip_touch_handle_);

        drvInput->CreateScalarComponent(props, "/input/joystick/x", &joystick_x_handle_,
                                        vr::VRScalarType_Absolute, vr::VRScalarUnits_NormalizedTwoSided);
        drvInput->CreateScalarComponent(props, "/input/joystick/y", &joystick_y_handle_,
                                        vr::VRScalarType_Absolute, vr::VRScalarUnits_NormalizedTwoSided);
        drvInput->CreateBooleanComponent(props, "/input/joystick/click", &joystick_click_handle_);
        drvInput->CreateBooleanComponent(props, "/input/joystick/touch", &joystick_touch_handle_);

        drvInput->CreateHapticComponent(props, "/output/haptic", &haptic_handle_);
    }

    // ---- Start tracking sources ----
    // SHM: lazy — will auto-open when OpticalMoves starts.
    // IMU: start UDP listener thread now.
    imu_receiver_.Start();

    // ---- Pose pump thread ----
    pose_thread_ = std::thread(&LightVRControllerDriver::PoseLoop, this);

    DriverLog("LightVRControllerDriver: activated (idx=%u)", unObjectId);
    return vr::VRInitError_None;
}

void LightVRControllerDriver::Deactivate() {
    if (!active_.exchange(false)) return;

    imu_receiver_.Stop();
    if (pose_thread_.joinable()) pose_thread_.join();

    ball_reader_.Close();
    device_index_.store(vr::k_unTrackedDeviceIndexInvalid);
    DriverLog("LightVRControllerDriver: deactivated");
}

// ============================================================
// Pose building
// ============================================================

vr::DriverPose_t LightVRControllerDriver::BuildPose() {
    vr::DriverPose_t pose{};

    // Standard identity frames — we're defining driver space == world space.
    pose.qWorldFromDriverRotation = { 1.0, 0.0, 0.0, 0.0 };
    pose.qDriverFromHeadRotation  = { 1.0, 0.0, 0.0, 0.0 };

    // ---- Position from camera ball tracking (SHM) ----
    const auto ball = ball_reader_.TryRead(/*staleness_ms*/ 150u);

    if (ball.found) {
        // Apply camera-to-world offset (identity until calibrated).
        pose.vecPosition[0] = ball.x_m + kCamOffsetX;
        pose.vecPosition[1] = ball.y_m + kCamOffsetY;
        pose.vecPosition[2] = ball.z_m + kCamOffsetZ;

        pose.poseIsValid      = true;
        pose.deviceIsConnected = true;
        pose.result           = vr::TrackingResult_Running_OK;
    } else {
        // Ball not visible — keep device connected but mark tracking lost.
        pose.poseIsValid       = false;
        pose.deviceIsConnected = true;
        pose.result            = vr::TrackingResult_Running_OutOfRange;
    }

    // ---- Rotation from ESP32 IMU (UDP binary) ----
    // Falls back to identity if ESP32 not connected yet.
    const auto q = imu_receiver_.GetRotation();
    pose.qRotation = { q.w, q.x, q.y, q.z };

    // Zero velocity — we don't estimate it yet.
    pose.vecVelocity[0]        = 0.f;
    pose.vecVelocity[1]        = 0.f;
    pose.vecVelocity[2]        = 0.f;
    pose.vecAngularVelocity[0] = 0.f;
    pose.vecAngularVelocity[1] = 0.f;
    pose.vecAngularVelocity[2] = 0.f;

    pose.shouldApplyHeadModel = false;
    pose.poseTimeOffset       = 0.0;

    return pose;
}

vr::DriverPose_t LightVRControllerDriver::GetPose() {
    return BuildPose();
}

// ============================================================
// Pose pump (~1 kHz)
// ============================================================

void LightVRControllerDriver::PoseLoop() {
    // Push at ~1 kHz so SteamVR has fresh data for reprojection.
    // The pump sleeps 1 ms, which is accurate enough given
    // the camera runs at 75 Hz and ESP32 IMU at 120 Hz.
    constexpr auto kInterval = std::chrono::milliseconds(1);

    while (active_.load(std::memory_order_relaxed)) {
        const uint32_t idx = device_index_.load(std::memory_order_relaxed);
        if (idx != vr::k_unTrackedDeviceIndexInvalid) {
            const vr::DriverPose_t pose = BuildPose();
            vr::VRServerDriverHost()->TrackedDevicePoseUpdated(idx, pose, sizeof(pose));
        }

        // No physical buttons/axes wired yet — keep components alive
        // so SteamVR Input and legacy games see a real VR controller.
        if (vr::IVRDriverInput* drvInput = vr::VRDriverInput()) {
            const vr::VRInputComponentHandle_t boolHandles[] = {
                button_a_handle_,
                button_b_handle_,
                button_x_handle_,
                button_y_handle_,
                button_system_handle_,
                trigger_click_handle_,
                trigger_touch_handle_,
                grip_click_handle_,
                grip_touch_handle_,
                joystick_click_handle_,
                joystick_touch_handle_,
            };
            for (const auto h : boolHandles) {
                if (h != vr::k_ulInvalidInputComponentHandle)
                    drvInput->UpdateBooleanComponent(h, false, 0.0);
            }
            const vr::VRInputComponentHandle_t scalarHandles[] = {
                trigger_value_handle_,
                grip_value_handle_,
                joystick_x_handle_,
                joystick_y_handle_,
            };
            for (const auto h : scalarHandles) {
                if (h != vr::k_ulInvalidInputComponentHandle)
                    drvInput->UpdateScalarComponent(h, 0.f, 0.0);
            }
        }

        std::this_thread::sleep_for(kInterval);
    }
}

} // namespace lightvr
