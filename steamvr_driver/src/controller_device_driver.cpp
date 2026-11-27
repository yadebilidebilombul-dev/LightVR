//============ Copyright (c) Valve Corporation, All rights reserved. ============
#include "controller_device_driver.h"

#include "driverlog.h"
#include <cmath>
#include <cstring>
#include <chrono>
#include <winsock2.h>
#include <ws2tcpip.h>
#pragma comment(lib, "Ws2_32.lib")

static const char *kDriverSettingsSection = "driver_lightvr";
static constexpr double kPi = 3.14159265358979323846;

static vr::HmdQuaternion_t NormalizeQuaternion(const vr::HmdQuaternion_t &q)
{
    const double length = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (length <= 0.0) {
        return {1.0, 0.0, 0.0, 0.0};
    }

    return {
        q.w / length,
        q.x / length,
        q.y / length,
        q.z / length
    };
}

LightVRControllerDriver::LightVRControllerDriver()
{
    DriverLog("LightVRControllerDriver: Constructor started");
    
    char serial_number[1024] = {};
    vr::VRSettings()->GetString(kDriverSettingsSection, "controller_serial_number", serial_number, sizeof(serial_number));
    serial_number_ = serial_number;

    if (serial_number_.empty())
        serial_number_ = "LightVR-CTRL-0001";

    DriverLog("LightVR Controller initialized with serial=%s", serial_number_.c_str());
}

LightVRControllerDriver::~LightVRControllerDriver()
{
    DriverLog("LightVRControllerDriver: Destructor");
}

vr::EVRInitError LightVRControllerDriver::Activate(uint32_t unObjectId)
{
    device_index_ = unObjectId;
    is_active_ = true;

    vr::PropertyContainerHandle_t container = vr::VRProperties()->TrackedDeviceToPropertyContainer(device_index_);

    vr::VRProperties()->SetStringProperty(container, vr::Prop_ModelNumber_String, "LightVR-Controller");
    vr::VRProperties()->SetStringProperty(container, vr::Prop_ManufacturerName_String, "LightVR");
    vr::VRProperties()->SetStringProperty(container, vr::Prop_TrackingSystemName_String, "LightVR");
    vr::VRProperties()->SetStringProperty(container, vr::Prop_SerialNumber_String, serial_number_.c_str());
    vr::VRProperties()->SetStringProperty(container, vr::Prop_RegisteredDeviceType_String, "controller:lightvr");
    vr::VRProperties()->SetStringProperty(container, vr::Prop_InputProfilePath_String, "{lightvr}/input/lightvr_controller_profile.json");
    vr::VRProperties()->SetStringProperty(container, vr::Prop_DriverVersion_String, "0.1.0");

    // Controller properties
    vr::VRProperties()->SetBoolProperty(container, vr::Prop_DeviceProvidesBatteryStatus_Bool, false);
    vr::VRProperties()->SetBoolProperty(container, vr::Prop_DeviceCanPowerOff_Bool, false);
    vr::VRProperties()->SetInt32Property(container, vr::Prop_DeviceClass_Int32, vr::TrackedDeviceClass_Controller);
    vr::VRProperties()->SetBoolProperty(container, vr::Prop_DeviceIsWireless_Bool, true);
    vr::VRProperties()->SetBoolProperty(container, vr::Prop_HasControllerComponent_Bool, true);
    
    // Set controller role to right hand
    vr::VRProperties()->SetInt32Property(container, vr::Prop_ControllerRoleHint_Int32, vr::TrackedControllerRole_RightHand);

    // Input components will be added in future for button support
    // button_handle_ = vr::k_ulInvalidInputComponentHandle;

    StartUdpServer();
    pose_thread_ = std::thread(&LightVRControllerDriver::PoseUpdateThread, this);
    
    return vr::VRInitError_None;
}

void LightVRControllerDriver::Deactivate()
{
    if (is_active_.exchange(false))
    {
        StopUdpServer();
        if (pose_thread_.joinable())
            pose_thread_.join();
    }
    device_index_ = vr::k_unTrackedDeviceIndexInvalid;
}

const char *LightVRControllerDriver::GetSerialNumber()
{
    return serial_number_.c_str();
}

void *LightVRControllerDriver::GetComponent(const char *pchComponentNameAndVersion)
{
    // Controller doesn't have display components
    return nullptr;
}

void LightVRControllerDriver::DebugRequest(const char *pchRequest, char *pchResponseBuffer, uint32_t unResponseBufferSize)
{
    if (unResponseBufferSize >= 1)
        pchResponseBuffer[0] = 0;
}

vr::DriverPose_t LightVRControllerDriver::GetPose()
{
    vr::DriverPose_t pose{};
    pose.qWorldFromDriverRotation.w = 1.0;
    pose.qWorldFromDriverRotation.x = 0.0;
    pose.qWorldFromDriverRotation.y = 0.0;
    pose.qWorldFromDriverRotation.z = 0.0;
    pose.qDriverFromHeadRotation.w = 1.0;
    pose.qDriverFromHeadRotation.x = 0.0;
    pose.qDriverFromHeadRotation.y = 0.0;
    pose.qDriverFromHeadRotation.z = 0.0;

    {
        std::lock_guard<std::mutex> lock(controller_data_mutex_);
        if (controller_data_.valid) {
            // Check if data is recent (within 100ms)
            auto now = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - controller_data_.timestamp).count();
            
            if (elapsed < 100) {
                // Use position from camera tracking
                pose.vecPosition[0] = controller_data_.x;
                pose.vecPosition[1] = controller_data_.y;
                pose.vecPosition[2] = controller_data_.z;
                
                // Use orientation from IMU
                pose.qRotation.w = controller_data_.qw;
                pose.qRotation.x = controller_data_.qx;
                pose.qRotation.y = controller_data_.qy;
                pose.qRotation.z = controller_data_.qz;
                
                pose.poseIsValid = true;
                pose.deviceIsConnected = true;
                pose.result = vr::TrackingResult_Running_OK;

                // Log pose being sent to SteamVR
                static int pose_log_counter = 0;
                if (++pose_log_counter % 100 == 0) {
                    DriverLog("Controller GetPose: Pos=[%.3f,%.3f,%.3f], Q=[%.3f,%.3f,%.3f,%.3f], Valid=%d, Result=%d",
                             pose.vecPosition[0], pose.vecPosition[1], pose.vecPosition[2],
                             pose.qRotation.w, pose.qRotation.x, pose.qRotation.y, pose.qRotation.z,
                             pose.poseIsValid, pose.result);
                }
            } else {
                // Data is stale
                controller_data_.valid = false;
                pose.poseIsValid = false;
                pose.deviceIsConnected = true;
                pose.result = vr::TrackingResult_Running_OutOfRange;
                DriverLog("Controller GetPose: Data stale (%ld ms old)", elapsed);
            }
        } else {
            // No data available
            pose.poseIsValid = false;
            pose.deviceIsConnected = true;
            pose.result = vr::TrackingResult_Uninitialized;
            static int no_data_counter = 0;
            if (++no_data_counter % 100 == 0) {
                DriverLog("Controller GetPose: No data available");
            }
        }
    }
    
    pose.shouldApplyHeadModel = false; // Controllers don't need head model
    pose.poseTimeOffset = 0.0f;
    
    // Set velocity and angular velocity to zero for now
    pose.vecVelocity[0] = 0.0f;
    pose.vecVelocity[1] = 0.0f;
    pose.vecVelocity[2] = 0.0f;
    pose.vecAngularVelocity[0] = 0.0f;
    pose.vecAngularVelocity[1] = 0.0f;
    pose.vecAngularVelocity[2] = 0.0f;
    
    return pose;
}

void LightVRControllerDriver::RunFrame()
{
    // Button input handling will be added in future
    // For now, just update tracking data
}

void LightVRControllerDriver::ProcessEvent(const vr::VREvent_t &vrevent)
{
    // Handle events if needed
}

void LightVRControllerDriver::EnterStandby()
{
    DriverLog("LightVR Controller entering standby mode");
}

void LightVRControllerDriver::PoseUpdateThread()
{
    while (is_active_)
    {
        if (device_index_ != vr::k_unTrackedDeviceIndexInvalid) {
            vr::DriverPose_t pose = GetPose();
            vr::VRServerDriverHost()->TrackedDevicePoseUpdated(device_index_, pose, sizeof(vr::DriverPose_t));
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

void LightVRControllerDriver::StartUdpServer()
{
    if (udp_server_running_.exchange(true))
        return;

    udp_server_thread_ = std::thread([this]() {
        WSADATA wsaData;
        if (WSAStartup(MAKEWORD(2, 2), &wsaData) != 0) {
            DriverLog("Controller StartUdpServer: WSAStartup failed");
            udp_server_running_ = false;
            return;
        }

        SOCKET udpSocket = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (udpSocket == INVALID_SOCKET) {
            DriverLog("Controller StartUdpServer: socket() failed");
            WSACleanup();
            udp_server_running_ = false;
            return;
        }

        // Set socket to non-blocking mode
        u_long mode = 1;
        ioctlsocket(udpSocket, FIONBIO, &mode);

        sockaddr_in addr;
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = inet_addr("127.0.0.1");
        addr.sin_port = htons(8889);

        if (bind(udpSocket, (sockaddr*)&addr, sizeof(addr)) == SOCKET_ERROR) {
            DriverLog("Controller StartUdpServer: bind() failed");
            closesocket(udpSocket);
            WSACleanup();
            udp_server_running_ = false;
            return;
        }

        DriverLog("Controller StartUdpServer: listening on 127.0.0.1:8889 for controller data");
        
        char buffer[512];
        sockaddr_in senderAddr;
        int senderAddrSize = sizeof(senderAddr);

        while (udp_server_running_) {
            int recvLen = recvfrom(udpSocket, buffer, sizeof(buffer) - 1, 0, 
                                   (sockaddr*)&senderAddr, &senderAddrSize);
            
            if (recvLen > 0) {
                buffer[recvLen] = '\0';
                
                // Parse JSON data
                try {
                    // Simple JSON parsing for our specific format
                    // Expected format: {"x":float,"y":float,"z":float,"qw":float,"qx":float,"qy":float,"qz":float,"button":bool,"seq":int}
                    float x = 0.0f, y = 0.0f, z = 0.0f;
                    float qw = 1.0f, qx = 0.0f, qy = 0.0f, qz = 0.0f;
                    bool button = false;
                    
                    // Parse using sscanf for simplicity (not full JSON parser)
                    // This is a simplified parser that works for our specific format
                    char button_str[16];
                    if (sscanf_s(buffer, "{\"x\":%f,\"y\":%f,\"z\":%f,\"qw\":%f,\"qx\":%f,\"qy\":%f,\"qz\":%f,\"button\":%s", 
                                 &x, &y, &z, &qw, &qx, &qy, &qz, button_str, (unsigned int)sizeof(button_str)) >= 7) {
                        // Parse button separately
                        button = (strstr(button_str, "true") != nullptr);
                        
                        std::lock_guard<std::mutex> lock(controller_data_mutex_);
                        controller_data_.x = x;
                        controller_data_.y = y;
                        controller_data_.z = z;
                        controller_data_.qw = qw;
                        controller_data_.qx = qx;
                        controller_data_.qy = qy;
                        controller_data_.qz = qz;
                        controller_data_.button = button;
                        controller_data_.valid = true;
                        controller_data_.timestamp = std::chrono::steady_clock::now();
                        
                        // Log every packet for debugging
                        DriverLog("Controller UDP: X=%.3f, Y=%.3f, Z=%.3f, Q=[%.3f,%.3f,%.3f,%.3f], Button=%d", 
                                 x, y, z, qw, qx, qy, qz, button);
                    }
                } catch (...) {
                    // Parse error, ignore
                }
            } else {
                int err = WSAGetLastError();
                if (err != WSAEWOULDBLOCK) {
                    DriverLog("Controller StartUdpServer: recvfrom error %d", err);
                }
            }
            
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }

        closesocket(udpSocket);
        WSACleanup();
        DriverLog("Controller StartUdpServer: UDP server stopped");
    });
}

void LightVRControllerDriver::StopUdpServer()
{
    if (!udp_server_running_.exchange(false))
        return;
    if (udp_server_thread_.joinable())
        udp_server_thread_.join();
}
