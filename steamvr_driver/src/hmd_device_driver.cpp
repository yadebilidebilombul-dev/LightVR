//============ Copyright (c) Valve Corporation, All rights reserved. ============
#include "hmd_device_driver.h"

#include "driverlog.h"
#include "video_generator.h"
#include <cmath>
#include <cstring>
#include <chrono>

#pragma comment(lib, "Ws2_32.lib")

#include <d3d11.h>
#include <dxgi1_2.h>
#include <wrl/client.h>

using Microsoft::WRL::ComPtr;

static const char *kDriverSettingsSection = "driver_lightvr";
static const char *kDisplaySettingsSection = "lightvr_display";
static constexpr double kPi = 3.14159265358979323846;

// IPD setting (Interpupillary Distance in meters)
// Modify this value to change the default IPD
static constexpr float kDefaultIPD = -0.074f;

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

static vr::HmdQuaternion_t MultiplyQuaternion(const vr::HmdQuaternion_t& q1, const vr::HmdQuaternion_t& q2)
{
    return {
        q1.w * q2.w - q1.x * q2.x - q1.y * q2.y - q1.z * q2.z,
        q1.w * q2.x + q1.x * q2.w + q1.y * q2.z - q1.z * q2.y,
        q1.w * q2.y - q1.x * q2.z + q1.y * q2.w + q1.z * q2.x,
        q1.w * q2.z + q1.x * q2.y - q1.y * q2.x + q1.z * q2.w
    };
}

LightVRHmdDriver::LightVRHmdDriver()
{
    DriverLog("LightVRHmdDriver: Constructor started");
    
    char model_number[1024] = {};
    vr::VRSettings()->GetString(kDriverSettingsSection, "model_number", model_number, sizeof(model_number));
    model_number_ = model_number;

    char serial_number[1024] = {};
    vr::VRSettings()->GetString(kDriverSettingsSection, "serial_number", serial_number, sizeof(serial_number));
    serial_number_ = serial_number;

    if (model_number_.empty())
        model_number_ = "LightVR-HMD";
    if (serial_number_.empty())
        serial_number_ = "LightVR-0001";

    LightVRDisplayConfig config{};
    config.window_x = vr::VRSettings()->GetInt32(kDisplaySettingsSection, "window_x");
    config.window_y = vr::VRSettings()->GetInt32(kDisplaySettingsSection, "window_y");
    config.window_width = vr::VRSettings()->GetInt32(kDisplaySettingsSection, "window_width");
    config.window_height = vr::VRSettings()->GetInt32(kDisplaySettingsSection, "window_height");
    config.render_width = vr::VRSettings()->GetInt32(kDisplaySettingsSection, "render_width");
    config.render_height = vr::VRSettings()->GetInt32(kDisplaySettingsSection, "render_height");
    config.stream_width = vr::VRSettings()->GetInt32(kDisplaySettingsSection, "stream_width");
    config.stream_height = vr::VRSettings()->GetInt32(kDisplaySettingsSection, "stream_height");

    DriverLog("LightVRHmdDriver: Display config - window: %dx%d@%d,%d, render: %dx%d, stream: %dx%d",
             config.window_width, config.window_height, config.window_x, config.window_y,
             config.render_width, config.render_height, config.stream_width, config.stream_height);

    display_component_ = std::make_unique<LightVRDisplayComponent>(config);
    virtual_display_ = std::make_unique<LightVRVirtualDisplay>(config);

    // Initialize new transport manager (will replace bridge client)
    transport_manager_ = std::make_unique<lightvr::TransportManager>();
    transport_manager_->SetTransportType(lightvr::TransportManager::TransportType::AUTO);
    transport_manager_->SetTargetAddress("192.168.0.2:4047"); // Default phone IP (WiFi fallback)
    
    // Set transport manager in virtual display
    virtual_display_->SetTransportManager(transport_manager_.get());
    
    // Start the transport manager
    transport_manager_->Start();
    DriverLog("TransportManager started (AUTO mode: USB + WiFi fallback)");
    
    // Set up callbacks for sensor data and settings
    transport_manager_->SetSensorCallback([this](const lightvr::SensorSample& sample) {
        // Handle sensor data (IMU) - store in thread-safe variable
        // Use atomic copy for better performance than mutex lock
        std::lock_guard<std::mutex> lock(sensor_data_mutex_);
        latest_sensor_ = sample;
        // This will replace bridge_client_.Refresh() logic
        // DriverLog("TransportManager: Received sensor data at t=%.2f", sample.t);
    });
    
    transport_manager_->SetSettingsCallback([this](const lightvr::FrameSettings& settings) {
        // Handle settings updates (ls, rs, ipd) - store in thread-safe variable
        std::lock_guard<std::mutex> lock(sensor_data_mutex_);
        latest_frame_settings_ = settings;
        // DriverLog("TransportManager: Received settings ls=%.2f rs=%.2f ipd=%d", 
        //           settings.ls, settings.rs, settings.ipd);
    });
    
    // Register codec change callback from TransportManager
    transport_manager_->SetCodecCallback([this](uint8_t codec_type) {
        SetSelectedCodec(codec_type);
    });
    
    // Initialize async JPEG encoder
    virtual_display_->InitializeAsyncEncoder();
    
#if USE_H264_ENCODING
    // Initialize H.264 encoder with streaming resolution (FFmpeg - deprecated)
    virtual_display_->InitializeH264Encoder(config.stream_width, config.stream_height);
#endif

#if USE_NVENC_ENCODING
    // Initialize NVENC encoder with streaming resolution if available
    if (lightvr::NVENCEncoder::IsNVENCAvailable()) {
        if (virtual_display_->InitializeNVENCEncoder(config.stream_width, config.stream_height)) {
            DriverLog("LightVR HMD initialized with NVENC encoder");
            virtual_display_->SetUseNVENC(true); // Enable NVENC by default
        } else {
            DriverLog("LightVR HMD: NVENC initialization failed, falling back to JPEG");
        }
    } else {
        DriverLog("LightVR HMD: NVENC not available on this system, using JPEG");
    }
#endif
    
    DriverLog("LightVR HMD initialized with async encoder");

    DriverLog("LightVR HMD model=%s serial=%s", model_number_.c_str(), serial_number_.c_str());
}

vr::EVRInitError LightVRHmdDriver::Activate(uint32_t unObjectId)
{
    device_index_ = unObjectId;
    is_active_ = true;
    frame_number_ = 0;

    vr::PropertyContainerHandle_t container = vr::VRProperties()->TrackedDeviceToPropertyContainer(device_index_);

    vr::VRProperties()->SetStringProperty(container, vr::Prop_ModelNumber_String, model_number_.c_str());
    vr::VRProperties()->SetStringProperty(container, vr::Prop_ManufacturerName_String, "LightVR");
    vr::VRProperties()->SetStringProperty(container, vr::Prop_TrackingSystemName_String, "LightVR");
    vr::VRProperties()->SetStringProperty(container, vr::Prop_SerialNumber_String, serial_number_.c_str());
    vr::VRProperties()->SetStringProperty(container, vr::Prop_RegisteredDeviceType_String, "hmd:lightvr");
    vr::VRProperties()->SetStringProperty(container, vr::Prop_InputProfilePath_String, "{lightvr}/input/lightvr_profile.json");
    vr::VRProperties()->SetStringProperty(container, vr::Prop_DriverVersion_String, "0.1.0");

    const float ipd = vr::VRSettings()->GetFloat(vr::k_pch_SteamVR_Section, vr::k_pch_SteamVR_IPD_Float);
    vr::VRProperties()->SetFloatProperty(container, vr::Prop_UserIpdMeters_Float, kDefaultIPD);
    DriverLog("LightVR HMD IPD set to %f meters (default)", kDefaultIPD);
    vr::VRProperties()->SetFloatProperty(container, vr::Prop_DisplayFrequency_Float, 90.f);
    vr::VRProperties()->SetFloatProperty(container, vr::Prop_UserHeadToEyeDepthMeters_Float, 0.0f);
    vr::VRProperties()->SetFloatProperty(container, vr::Prop_SecondsFromVsyncToPhotons_Float, 0.011f); // 11ms for 90 FPS
    vr::VRProperties()->SetBoolProperty(container, vr::Prop_IsOnDesktop_Bool, false);
    vr::VRProperties()->SetBoolProperty(container, vr::Prop_DisplayDebugMode_Bool, true);
    vr::VRProperties()->SetBoolProperty(container, vr::Prop_HasVirtualDisplayComponent_Bool, true);
    vr::VRProperties()->SetBoolProperty(container, vr::Prop_Hmd_SupportsRoomViewDirect_Bool, true);
    
    // HMD properties for SteamVR recognition
    vr::VRProperties()->SetBoolProperty(container, vr::Prop_DeviceProvidesBatteryStatus_Bool, false);
    vr::VRProperties()->SetBoolProperty(container, vr::Prop_DeviceCanPowerOff_Bool, false);
    vr::VRProperties()->SetInt32Property(container, vr::Prop_DeviceClass_Int32, vr::TrackedDeviceClass_HMD);
    vr::VRProperties()->SetBoolProperty(container, vr::Prop_ContainsProximitySensor_Bool, false);
    vr::VRProperties()->SetBoolProperty(container, vr::Prop_DeviceIsWireless_Bool, true);

    StartHttpServer();
    StartUdpServer();
    
    // Start the new transport manager
    if (transport_manager_) {
        transport_manager_->Start();
        DriverLog("LightVR HMD: Transport manager started");
    }
    
    pose_thread_ = std::thread(&LightVRHmdDriver::PoseUpdateThread, this);
    return vr::VRInitError_None;
}

void *LightVRHmdDriver::GetComponent(const char *pchComponentNameAndVersion)
{
    if (std::strcmp(pchComponentNameAndVersion, vr::IVRDisplayComponent_Version) == 0)
    {
        return display_component_.get();
    }
    if (std::strcmp(pchComponentNameAndVersion, vr::IVRVirtualDisplay_Version) == 0)
    {
        return virtual_display_.get();
    }
    return nullptr;
}

void LightVRHmdDriver::DebugRequest(const char *pchRequest, char *pchResponseBuffer, uint32_t unResponseBufferSize)
{
    if (unResponseBufferSize >= 1)
        pchResponseBuffer[0] = 0;
}

vr::DriverPose_t LightVRHmdDriver::GetPose()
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

    // Get sensor data from TransportManager
    lightvr::SensorSample sensor_sample;
    {
        std::lock_guard<std::mutex> lock(sensor_data_mutex_);
        sensor_sample = latest_sensor_;
    }
    
    const float *rot = sensor_sample.rot;

    // Add null check for rotation data
    if (!rot) {
        // Return default pose if no rotation data available
        pose.qRotation.w = 1.0;
        pose.qRotation.x = 0.0;
        pose.qRotation.y = 0.0;
        pose.qRotation.z = 0.0;
        pose.poseIsValid = true;
        pose.deviceIsConnected = true;
        pose.result = vr::TrackingResult_Running_OK;
        pose.shouldApplyHeadModel = true;
        pose.poseTimeOffset = 0.0f;
        return pose;
    }
    
    const float ax = rot[0];
    const float ay = rot[1];
    const float az = rot[2];
    const float aw = rot[3];

    // 1. Сырой кватернион из Android
    const vr::HmdQuaternion_t q_raw = {aw, ax, ay, az};

    // 2. Коррекция мировой системы координат (World Frame)
    // Android: Z смотрит вверх, Y на север.
    // SteamVR: Y смотрит вверх, -Z на север.
    // Выполняем поворот на -90 градусов вокруг оси X.
    const double angle_x = -kPi / 2.0;
    vr::HmdQuaternion_t q_world = {
        std::cos(angle_x / 2.0),
        std::sin(angle_x / 2.0),
        0.0,
        0.0
    };

    // 3. Коррекция ориентации телефона (Landscape Left -> HMD)
    // В Landscape Left телефон повернут на -90 градусов вокруг оси Z относительно портретного режима.
    const double angle_z = -kPi / 2.0;
    vr::HmdQuaternion_t q_device = {
        std::cos(angle_z / 2.0),
        0.0,
        0.0,
        std::sin(angle_z / 2.0)
    };

    // 4. Применяем трансформации: Q_final = Q_world * Q_raw * Q_device
    vr::HmdQuaternion_t q_step1 = MultiplyQuaternion(q_world, q_raw);
    pose.qRotation = NormalizeQuaternion(MultiplyQuaternion(q_step1, q_device));

    // Removed debug logging for performance optimization
    // DriverLog("IMU corrected: SteamVR=[%.3f,%.3f,%.3f,%.3f]",
    //     pose.qRotation.w, pose.qRotation.x, pose.qRotation.y, pose.qRotation.z);

    // Use UDP coordinates from camFind.py if available
    {
        std::lock_guard<std::mutex> lock(udp_position_mutex_);
        if (udp_position_.valid) {
            // Check if data is recent (within 100ms)
            auto now = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - udp_position_.timestamp).count();
            
            if (elapsed < 100) {
                pose.vecPosition[0] = udp_position_.x;
                pose.vecPosition[1] = udp_position_.y;
                pose.vecPosition[2] = udp_position_.z;
            } else {
                // Data is stale, fall back to phone visual odometry
                udp_position_.valid = false;
                pose.vecPosition[0] = sensor_sample.pose[0];
                pose.vecPosition[1] = sensor_sample.pose[1];
                pose.vecPosition[2] = sensor_sample.pose[2];
            }
        } else {
            // No UDP data available, use phone visual odometry
            pose.vecPosition[0] = sensor_sample.pose[0];
            pose.vecPosition[1] = sensor_sample.pose[1];
            pose.vecPosition[2] = sensor_sample.pose[2];
        }
    }
    
    pose.poseIsValid = (sensor_sample.t > 0.0);
    pose.deviceIsConnected = true;
    pose.result = vr::TrackingResult_Running_OK;
    pose.shouldApplyHeadModel = true;
    
    // Important: Set pose time for SteamVR to recognize as active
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

void LightVRHmdDriver::PoseUpdateThread()
{
    while (is_active_)
    {
        // Only update pose if device index is valid
        if (device_index_ != vr::k_unTrackedDeviceIndexInvalid) {
            vr::DriverPose_t pose = GetPose();
            vr::VRServerDriverHost()->TrackedDevicePoseUpdated(device_index_, pose, sizeof(vr::DriverPose_t));
        }
        // Update pose at ~250Hz for smooth tracking (4ms) - reduced from 1000Hz to reduce CPU load
        std::this_thread::sleep_for(std::chrono::milliseconds(4));
    }
}

void LightVRHmdDriver::EnterStandby()
{
    DriverLog("LightVR entering standby mode");
    // Set standby flag to pause heavy operations
    if (virtual_display_) {
        virtual_display_->SetStandbyMode(true);
    }
}

void LightVRHmdDriver::LeaveStandby()
{
    DriverLog("LightVR leaving standby mode");
    // Reset standby flag and reinitialize resources if needed
    if (virtual_display_) {
        virtual_display_->SetStandbyMode(false);
        virtual_display_->ValidateResources(); // Check and reinitialize D3D11 resources
    }
}

void LightVRHmdDriver::SetSelectedCodec(uint8_t codec_type)
{
    DriverLog("LightVRHmdDriver: Setting selected codec to %d (0=JPEG, 1=H.264)", codec_type);
    // Forward to virtual display
    if (virtual_display_) {
#if USE_NVENC_ENCODING
        // Prefer NVENC if available
        if (codec_type == 1 && lightvr::NVENCEncoder::IsNVENCAvailable()) {
            virtual_display_->SetUseNVENC(true);
        } else {
            virtual_display_->SetUseNVENC(false);
        }
#endif
#if USE_H264_ENCODING
        virtual_display_->SetUseH264(codec_type == 1);
#endif
    }
}

void LightVRHmdDriver::Deactivate()
{
    if (is_active_.exchange(false))
    {
        StopHttpServer();
        StopUdpServer();
        
        // Stop the new transport manager
        if (transport_manager_) {
            transport_manager_->Stop();
            DriverLog("LightVR HMD: Transport manager stopped");
        }
        
        if (pose_thread_.joinable())
            pose_thread_.join();
        
    }

    // IMPORTANT: Set shutdown flag FIRST to prevent new frames from being processed
    // This prevents callbacks from accessing destroyed objects
    if (virtual_display_) {
        virtual_display_->SetShuttingDown();
        
        // Give pending callbacks time to complete (100ms grace period)
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        
        // Shutdown async encoder - this will wait for all pending frames to complete
        virtual_display_->ShutdownAsyncEncoder();
        
#if USE_NVENC_ENCODING
        // Shutdown NVENC encoder
        virtual_display_->ShutdownNVENCEncoder();
#endif

#if USE_H264_ENCODING
        // Shutdown H.264 encoder
        virtual_display_->ShutdownH264Encoder();
#endif
    }

    // Cleanup GDI+ resources globally
    lightvr::VideoGenerator::ShutdownGDIPlus();

    device_index_ = vr::k_unTrackedDeviceIndexInvalid;
}

void LightVRHmdDriver::ApplyUserIpd(float ipd)
{
    if (device_index_ == vr::k_unTrackedDeviceIndexInvalid) {
        DriverLog("ApplyUserIpd: device index invalid");
        return;
    }
    vr::PropertyContainerHandle_t container = vr::VRProperties()->TrackedDeviceToPropertyContainer(device_index_.load());
    vr::VRProperties()->SetFloatProperty(container, vr::Prop_UserIpdMeters_Float, ipd);
    DriverLog("ApplyUserIpd: IPD set to %f meters", ipd);
}

void LightVRHmdDriver::StartHttpServer()
{
    if (http_running_.exchange(true))
        return;

    http_thread_ = std::thread([this]() {
        WSADATA wsaData;
        if (WSAStartup(MAKEWORD(2,2), &wsaData) != 0) {
            DriverLog("StartHttpServer: WSAStartup failed");
            http_running_ = false;
            return;
        }

        SOCKET listenSock = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        if (listenSock == INVALID_SOCKET) {
            DriverLog("StartHttpServer: socket() failed");
            WSACleanup();
            http_running_ = false;
            return;
        }

        sockaddr_in addr;
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = inet_addr("127.0.0.1");
        addr.sin_port = htons(5000);

        if (bind(listenSock, (sockaddr*)&addr, sizeof(addr)) == SOCKET_ERROR) {
            DriverLog("StartHttpServer: bind() failed");
            closesocket(listenSock);
            WSACleanup();
            http_running_ = false;
            return;
        }

        if (listen(listenSock, SOMAXCONN) == SOCKET_ERROR) {
            DriverLog("StartHttpServer: listen() failed");
            closesocket(listenSock);
            WSACleanup();
            http_running_ = false;
            return;
        }

        DriverLog("StartHttpServer: listening on 127.0.0.1:5000");
        while (http_running_) {
            fd_set set;
            FD_ZERO(&set);
            FD_SET(listenSock, &set);
            timeval timeout;
            timeout.tv_sec = 1;
            timeout.tv_usec = 0;
            int sel = select(0, &set, NULL, NULL, &timeout);
            if (sel <= 0)
                continue;
            SOCKET client = accept(listenSock, NULL, NULL);
            if (client == INVALID_SOCKET)
                continue;

            // Set a receive timeout so we don't block forever
            int recvTimeoutMs = 2000; // 2s
            setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, (const char*)&recvTimeoutMs, sizeof(recvTimeoutMs));

            std::string request;
            char buf[1024];
            int n = 0;
            bool headers_received = false;
            int content_length = 0;

            // Read until headers complete
            while (true) {
                n = recv(client, buf, sizeof(buf), 0);
                if (n > 0) {
                    request.append(buf, n);
                    if (!headers_received) {
                        auto pos = request.find("\r\n\r\n");
                        if (pos != std::string::npos) {
                            headers_received = true;
                            // Parse Content-Length (if any)
                            std::string headers = request.substr(0, pos);
                            std::string::size_type cl_pos = headers.find("Content-Length:");
                            if (cl_pos == std::string::npos) {
                                // try lowercase
                                cl_pos = headers.find("content-length:");
                            }
                            if (cl_pos != std::string::npos) {
                                cl_pos += std::string("Content-Length:").length();
                                // skip spaces
                                while (cl_pos < headers.size() && (headers[cl_pos] == ' ' || headers[cl_pos] == '\t')) cl_pos++;
                                try {
                                    content_length = std::stoi(headers.substr(cl_pos));
                                } catch (...) { content_length = 0; }
                            }

                            // If content_length is zero, break (no body expected)
                            if (content_length == 0) break;

                            // Check if body already fully received
                            size_t body_have = request.size() - (pos + 4);
                            if ((int)body_have >= content_length) break;
                        }
                    } else {
                        // headers already received, check if we have enough body
                        auto pos = request.find("\r\n\r\n");
                        if (pos != std::string::npos) {
                            size_t body_have = request.size() - (pos + 4);
                            if ((int)body_have >= content_length) break;
                        }
                    }
                } else if (n == 0) {
                    // connection closed by peer
                    break;
                } else {
                    int err = WSAGetLastError();
                    DriverLog("StartHttpServer: recv error %d", err);
                    break;
                }

                // Safety: don't read more than some limit
                if (request.size() > 64 * 1024) break;
            }

            // Extract body
            std::string body;
            auto body_pos = request.find("\r\n\r\n");
            if (body_pos != std::string::npos) {
                body = request.substr(body_pos + 4);
                if (content_length > 0 && (int)body.size() > content_length) body = body.substr(0, content_length);
            }

            // Check for codec selection request
            if (request.find("/codec") != std::string::npos) {
                // Parse codec type from body (0=JPEG, 1=H.264)
                uint8_t codec_type = 0; // Default to JPEG
                try {
                    if (!body.empty()) {
                        codec_type = static_cast<uint8_t>(std::stoi(body));
                    }
                } catch (...) {
                    codec_type = 0;
                }
                SetSelectedCodec(codec_type);
                
                const std::string ok = "HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nContent-Length: 2\r\nConnection: close\r\n\r\nOK";
                int sent = 0;
                const char* data = ok.c_str();
                int tosend = (int)ok.size();
                while (sent < tosend) {
                    int s = send(client, data + sent, tosend - sent, 0);
                    if (s == SOCKET_ERROR) { DriverLog("StartHttpServer: send error %d", WSAGetLastError()); break; }
                    sent += s;
                }
                closesocket(client);
                continue;
            }

            // Try to extract first numeric token from body
            float ipd = 0.0f;
            size_t p1 = body.find_first_of("0123456789-");
            if (p1 != std::string::npos) {
                size_t p2 = body.find_first_not_of("0123456789+-.eE", p1);
                std::string num = body.substr(p1, p2==std::string::npos ? std::string::npos : p2 - p1);
                bool success = false;
                try {
                    ipd = std::stof(num);
                    ApplyUserIpd(ipd);
                    success = true;
                } catch (...) {
                    success = false;
                }

                if (success) {
                    const std::string ok = "HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\nContent-Length: 2\r\nConnection: close\r\n\r\nOK";
                    int sent = 0;
                    const char* data = ok.c_str();
                    int tosend = (int)ok.size();
                    while (tosend > 0) {
                        int s = send(client, data + sent, tosend, 0);
                        if (s == SOCKET_ERROR) { DriverLog("StartHttpServer: send error %d", WSAGetLastError()); break; }
                        sent += s; tosend -= s;
                    }
                } else {
                    const std::string bad = "HTTP/1.1 400 Bad Request\r\nContent-Length: 11\r\nConnection: close\r\n\r\nBad Request";
                    send(client, bad.c_str(), (int)bad.size(), 0);
                }
            } else {
                const std::string bad = "HTTP/1.1 400 Bad Request\r\nContent-Length: 11\r\nConnection: close\r\n\r\nBad Request";
                send(client, bad.c_str(), (int)bad.size(), 0);
            }

            shutdown(client, SD_BOTH);
            closesocket(client);
        }
        closesocket(listenSock);
        WSACleanup();
    });
}

void LightVRHmdDriver::StopHttpServer()
{
    if (!http_running_.exchange(false))
        return;
    if (http_thread_.joinable())
        http_thread_.join();
}

void LightVRHmdDriver::StartUdpServer()
{
    if (udp_server_running_.exchange(true))
        return;

    udp_server_thread_ = std::thread([this]() {
        WSADATA wsaData;
        if (WSAStartup(MAKEWORD(2, 2), &wsaData) != 0) {
            DriverLog("StartUdpServer: WSAStartup failed");
            udp_server_running_ = false;
            return;
        }

        SOCKET udpSocket = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (udpSocket == INVALID_SOCKET) {
            DriverLog("StartUdpServer: socket() failed");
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
        addr.sin_port = htons(8888);

        if (bind(udpSocket, (sockaddr*)&addr, sizeof(addr)) == SOCKET_ERROR) {
            DriverLog("StartUdpServer: bind() failed");
            closesocket(udpSocket);
            WSACleanup();
            udp_server_running_ = false;
            return;
        }

        DriverLog("StartUdpServer: listening on 127.0.0.1:8888 for XYZ coordinates");
        
        char buffer[128];
        sockaddr_in senderAddr;
        int senderAddrSize = sizeof(senderAddr);

        while (udp_server_running_) {
            int recvLen = recvfrom(udpSocket, buffer, sizeof(buffer) - 1, 0, 
                                   (sockaddr*)&senderAddr, &senderAddrSize);
            
            if (recvLen > 0) {
                buffer[recvLen] = '\0';
                
                // Parse XYZ coordinates from format: "x,y,z"
                float x = 0.0f, y = 0.0f, z = 0.0f;
                int parsed = sscanf_s(buffer, "%f,%f,%f", &x, &y, &z);
                
                if (parsed == 3) {
                    std::lock_guard<std::mutex> lock(udp_position_mutex_);
                    udp_position_.x = x;
                    udp_position_.y = y;
                    udp_position_.z = z;
                    udp_position_.valid = true;
                    udp_position_.timestamp = std::chrono::steady_clock::now();
                    
                    // Log occasionally to avoid spam
                    static int log_counter = 0;
                    if (++log_counter % 100 == 0) {
                        DriverLog("UDP: Received XYZ - X=%.3f, Y=%.3f, Z=%.3f", x, y, z);
                    }
                }
            } else {
                int err = WSAGetLastError();
                if (err != WSAEWOULDBLOCK) {
                    DriverLog("StartUdpServer: recvfrom error %d", err);
                }
            }
            
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }

        closesocket(udpSocket);
        WSACleanup();
        DriverLog("StartUdpServer: UDP server stopped");
    });
}

void LightVRHmdDriver::StopUdpServer()
{
    if (!udp_server_running_.exchange(false))
        return;
    if (udp_server_thread_.joinable())
        udp_server_thread_.join();
}

const std::string &LightVRHmdDriver::GetSerialNumber()
{
    return serial_number_;
}

void LightVRHmdDriver::RunFrame()
{
    frame_number_++;
    
    // bridge_client_.Refresh() is no longer needed here
    // TransportManager handles sensor data reception in its own thread
    
    // Periodic GDI+ health check (every 1000 frames)
    if (frame_number_ % 1000 == 0) {
        lightvr::VideoGenerator::CheckGDIPlusHealth();
    }
    
    // Periodic D3D11 resource validation (every 500 frames)
    if (frame_number_ % 500 == 0 && virtual_display_) {
        virtual_display_->ValidateResources();
    }
}

void LightVRHmdDriver::ProcessEvent(const vr::VREvent_t &vrevent)
{
    // Handle standby events
    if (vrevent.eventType == vr::VREvent_Quit) {
        DriverLog("VREvent_Quit received");
    } else if (vrevent.eventType == vr::VREvent_DriverRequestedQuit) {
        DriverLog("VREvent_DriverRequestedQuit received");
    } else if (vrevent.eventType == vr::VREvent_EnterStandbyMode) {
        DriverLog("VREvent_EnterStandbyMode received");
        EnterStandby();
    } else if (vrevent.eventType == vr::VREvent_LeaveStandbyMode) {
        DriverLog("VREvent_LeaveStandbyMode received");
        LeaveStandby();
    }
}

LightVRVirtualDisplay* LightVRHmdDriver::GetVirtualDisplay()
{
    return virtual_display_.get();
}

LightVRDisplayComponent::LightVRDisplayComponent(const LightVRDisplayConfig &config)
    : config_(config)
{
}

bool LightVRDisplayComponent::IsDisplayOnDesktop()
{
    return false;
}

bool LightVRDisplayComponent::IsDisplayRealDisplay()
{
    return false;
}

void LightVRDisplayComponent::GetRecommendedRenderTargetSize(uint32_t *pnWidth, uint32_t *pnHeight)
{
    *pnWidth = static_cast<uint32_t>(config_.render_width);
    *pnHeight = static_cast<uint32_t>(config_.render_height);
}

void LightVRDisplayComponent::GetEyeOutputViewport(vr::EVREye eEye, uint32_t *pnX, uint32_t *pnY, uint32_t *pnWidth, uint32_t *pnHeight)
{
    *pnY = 0;
    *pnWidth = static_cast<uint32_t>(config_.window_width / 2);
    *pnHeight = static_cast<uint32_t>(config_.window_height);
    if (eEye == vr::Eye_Left)
        *pnX = 0;
    else
        *pnX = static_cast<uint32_t>(config_.window_width / 2);
}

void LightVRDisplayComponent::GetProjectionRaw(vr::EVREye eEye, float *pfLeft, float *pfRight, float *pfTop, float *pfBottom)
{
    // Approximate IPD-aware per-eye FOV for a twin-lens HMD.
    // Keep the values close to a normal 90°-100° HMD without turning the render
    // into a flat, uncorrected projection.
    const float eye_offset = (eEye == vr::Eye_Left) ? -0.18f : 0.18f;
    *pfLeft = -1.00f + eye_offset;
    *pfRight = 1.00f + eye_offset;
    *pfTop = -1.00f;
    *pfBottom = 1.00f;
}

vr::DistortionCoordinates_t LightVRDisplayComponent::ComputeDistortion(vr::EVREye eEye, float fU, float fV)
{
    // Lens distortion approximation: scale UV radially, with a small eye offset.
    // This preserves the correct stereo split while avoiding a totally flat lens model.
    const float cx = 0.5f + ((eEye == vr::Eye_Left) ? -0.02f : 0.02f);
    const float cy = 0.5f;
    const float x = (fU - cx) * 2.0f;
    const float y = (fV - cy) * 2.0f;
    const float r2 = x * x + y * y;
    const float barrel = 1.0f + 0.22f * r2 + 0.08f * r2 * r2;

    const float u = cx + (x * barrel) * 0.5f;
    const float v = cy + (y * barrel) * 0.5f;

    vr::DistortionCoordinates_t coords{};
    coords.rfBlue[0] = u;
    coords.rfBlue[1] = v;
    coords.rfGreen[0] = u;
    coords.rfGreen[1] = v;
    coords.rfRed[0] = u;
    coords.rfRed[1] = v;
    return coords;
}

void LightVRDisplayComponent::GetWindowBounds(int32_t *pnX, int32_t *pnY, uint32_t *pnWidth, uint32_t *pnHeight)
{
    *pnX = config_.window_x;
    *pnY = config_.window_y;
    *pnWidth = static_cast<uint32_t>(config_.window_width);
    *pnHeight = static_cast<uint32_t>(config_.window_height);
}

bool LightVRDisplayComponent::ComputeInverseDistortion(vr::HmdVector2_t *pResult, vr::EVREye eEye, uint32_t unChannel, float fU, float fV)
{
    if (!pResult) return false;

    const float cx = 0.5f + ((eEye == vr::Eye_Left) ? -0.02f : 0.02f);
    const float cy = 0.5f;
    const float x = (fU - cx) * 2.0f;
    const float y = (fV - cy) * 2.0f;
    const float r2 = x * x + y * y;
    const float inverse_barrel = 1.0f / (1.0f + 0.22f * r2 + 0.08f * r2 * r2);

    pResult->v[0] = cx + x * inverse_barrel * 0.5f;
    pResult->v[1] = cy + y * inverse_barrel * 0.5f;
    return true;
}

// ============================================================
// VIRTUAL DISPLAY COMPONENT
// ============================================================

// Initialize static pipeline metrics
PipelineMetrics LightVRVirtualDisplay::pipeline_metrics_;

void PipelineMetrics::LogMetrics() {
    auto now = std::chrono::steady_clock::now();
    auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count();
    
    if (now_ms - last_log_time.load() < log_interval_ms.load()) {
        return; // Not time to log yet
    }
    
    last_log_time.store(now_ms);
    
    uint64_t steamvr = steamvr_frames.exchange(0);
    uint64_t capture = texture_capture_frames.exchange(0);
    uint64_t encode = encoding_frames.exchange(0);
    uint64_t transport = transport_frames.exchange(0);
    
    uint64_t capture_total = texture_capture_total_us.exchange(0);
    uint64_t encode_total = encoding_total_us.exchange(0);
    uint64_t transport_total = transport_total_us.exchange(0);
    
    uint64_t capture_max = texture_capture_max_us.exchange(0);
    uint64_t encode_max = encoding_max_us.exchange(0);
    uint64_t transport_max = transport_max_us.exchange(0);
    
    double elapsed_sec = log_interval_ms.load() / 1000.0;
    
    DriverLog("=== Pipeline Stats (%.1fs window) ===", elapsed_sec);
    DriverLog("SteamVR FPS: %.1f", steamvr / elapsed_sec);
    
    if (capture > 0) {
        double capture_avg_ms = capture_total / (double)capture / 1000.0;
        double capture_max_ms = capture_max / 1000.0;
        DriverLog("Capture: %.1f FPS | avg: %.2fms, max: %.2fms", 
                 capture / elapsed_sec, capture_avg_ms, capture_max_ms);
    }
    
    if (encode > 0) {
        double encode_avg_ms = encode_total / (double)encode / 1000.0;
        double encode_max_ms = encode_max / 1000.0;
        DriverLog("Encoding: %.1f FPS | avg: %.2fms, max: %.2fms", 
                 encode / elapsed_sec, encode_avg_ms, encode_max_ms);
    }
    
    if (transport > 0) {
        double transport_avg_ms = transport_total / (double)transport / 1000.0;
        double transport_max_ms = transport_max / 1000.0;
        DriverLog("Transport: %.1f FPS | avg: %.2fms, max: %.2fms", 
                 transport / elapsed_sec, transport_avg_ms, transport_max_ms);
    }
    
    if (capture > 0 && encode > 0) {
        double total_avg_ms = (capture_total + encode_total + transport_total) / (double)capture / 1000.0;
        DriverLog("Total latency: %.2fms avg", total_avg_ms);
    }
    DriverLog("========================================");
}

LightVRVirtualDisplay::LightVRVirtualDisplay(const LightVRDisplayConfig &config)
    : config_(config)
{
}

LightVRVirtualDisplay::~LightVRVirtualDisplay()
{
    // Clear frame queue
    std::lock_guard<std::mutex> lock(frame_queue_mutex_);
    while (!frame_queue_.empty()) {
        frame_queue_.pop();
    }
}

void LightVRVirtualDisplay::Present(const vr::PresentInfo_t *pPresentInfo, uint32_t unPresentInfoSize)
{
    static int present_log_counter = 0;
    if (++present_log_counter % 300 == 0) { // Reduced from 60 to 300 for less logging overhead
        DriverLog("Present: Called (frame %d)", present_log_counter);
    }
    
    // Count SteamVR frames
    pipeline_metrics_.steamvr_frames.fetch_add(1);
    
    try {
        if (!pPresentInfo || unPresentInfoSize < sizeof(vr::PresentInfo_t)) {
            DriverLog("Present: Invalid PresentInfo parameters");
            return;
        }

        // Check if transport manager is available
        if (!transport_manager_ || !transport_manager_->IsRunning()) {
            static int transport_log_counter = 0;
            if (++transport_log_counter % 300 == 0) {
                DriverLog("Present: Transport manager not available or not running");
            }
            return;
        }

        // Skip processing in standby mode
        if (is_standby_mode_.load()) {
            static int standby_log_counter = 0;
            if (++standby_log_counter % 300 == 0) {
                DriverLog("Present: Standby mode active, skipping");
            }
            return;
        }

        // Check frame queue size and drop if full
        {
            std::lock_guard<std::mutex> lock(frame_queue_mutex_);
            if (frame_queue_.size() >= MAX_FRAME_QUEUE_SIZE) {
                static int queue_full_counter = 0;
                if (++queue_full_counter % 30 == 0) {
                    DriverLog("Present: Frame queue full (%d frames), dropping", (int)frame_queue_.size());
                }
                // Queue is full, drop this frame
                // AdjustDynamicQuality(0); // Commented out - using fixed quality
                return;
            }
        }

        // Capture the texture from SteamVR compositor with timing
        auto capture_start = std::chrono::high_resolution_clock::now();
        
        std::vector<uint8_t> bgr_data;
        int width = 0, height = 0;

        if (CaptureTexture(pPresentInfo->backbufferTextureHandle, bgr_data, width, height)) {
            auto capture_end = std::chrono::high_resolution_clock::now();
            auto capture_us = std::chrono::duration_cast<std::chrono::microseconds>(capture_end - capture_start).count();
            
            // Update capture metrics
            pipeline_metrics_.texture_capture_frames.fetch_add(1);
            pipeline_metrics_.texture_capture_total_us.fetch_add(capture_us);
            
            // Update max with atomic compare-and-swap
            uint64_t current_max = pipeline_metrics_.texture_capture_max_us.load();
            while (capture_us > current_max && 
                   !pipeline_metrics_.texture_capture_max_us.compare_exchange_weak(current_max, capture_us)) {
                current_max = pipeline_metrics_.texture_capture_max_us.load();
            }
            
            static int capture_log_counter = 0;
            if (++capture_log_counter % 300 == 0) {
                DriverLog("Present: Texture captured successfully %dx%d, %zu bytes in %lldus", 
                         width, height, bgr_data.size(), capture_us);
            }
            
            // Add frame to queue
            {
                std::lock_guard<std::mutex> lock(frame_queue_mutex_);
                QueuedFrame queued_frame;
                queued_frame.bgr_data = std::move(bgr_data);
                queued_frame.width = width;
                queued_frame.height = height;
                queued_frame.frame_id = frame_counter_.fetch_add(1);
                frame_queue_.push(std::move(queued_frame));
            }

            // Process queue asynchronously without re-entering from the encoder callback.
            if (!is_processing_queue_.load() && !is_shutting_down_.load()) {
                ProcessFrameQueue();
            }
        } else {
            static int capture_fail_counter = 0;
            if (++capture_fail_counter % 30 == 0) {
                DriverLog("Present: CaptureTexture failed");
            }
        }
        
        // Log metrics periodically
        pipeline_metrics_.LogMetrics();
        
    } catch (const std::exception& e) {
        DriverLog("Present: Exception: %s", e.what());
    } catch (...) {
        DriverLog("Present: Unknown exception");
    }
}

void LightVRVirtualDisplay::WaitForPresent()
{
}

void LightVRVirtualDisplay::ProcessFrameQueue()
{
    static int process_log_counter = 0;
    if (++process_log_counter % 300 == 0) {
        DriverLog("ProcessFrameQueue: Called (frame %d)", process_log_counter);
    }
    
    try {
        // Prevent re-entry (non-recursive processing)
        if (is_processing_queue_.exchange(true)) {
            return; // Already processing, will be called again after completion
        }

        // Process frames in a loop until queue is empty
        while (true) {
            // Check if shutting down before processing
            if (is_shutting_down_.load()) {
                is_processing_queue_.store(false);
                return;
            }

            // Get next frame from queue
            QueuedFrame frame;
            {
                std::lock_guard<std::mutex> lock(frame_queue_mutex_);
                if (frame_queue_.empty()) {
                    is_processing_queue_.store(false);
                    return; // Queue empty, done processing
                }
                frame = std::move(frame_queue_.front());
                frame_queue_.pop();
            }

            // Send to async encoder (JPEG or H.264 based on runtime flag)
#if USE_NVENC_ENCODING
            if (use_nvenc_.load() && nvenc_encoder_ && nvenc_encoder_->IsRunning()) {
                static int nvenc_log_counter = 0;
                if (++nvenc_log_counter % 300 == 0) {
                    DriverLog("ProcessFrameQueue: Using NVENC encoder");
                }
                // Use NVENC encoder (hardware-accelerated H.264)
                auto* shutdown_ptr = &is_shutting_down_;
                auto* processing_ptr = &is_processing_queue_;
                auto* transport_ptr = transport_manager_;
                auto* metrics_ptr = &pipeline_metrics_;
                auto encode_start = std::chrono::high_resolution_clock::now();

                auto callback = [this, transport_ptr, shutdown_ptr, processing_ptr, metrics_ptr, encode_start](const std::vector<uint8_t>& nvenc_data, uint64_t frame_id) {
                    try {
                        if (shutdown_ptr->load()) {
                            processing_ptr->store(false);
                            return;
                        }

                        if (!nvenc_data.empty() && transport_ptr) {
                            auto encode_end = std::chrono::high_resolution_clock::now();
                            auto encode_us = std::chrono::duration_cast<std::chrono::microseconds>(encode_end - encode_start).count();
                            
                            // Update encoding metrics
                            metrics_ptr->encoding_frames.fetch_add(1);
                            metrics_ptr->encoding_total_us.fetch_add(encode_us);
                            
                            // Update max with atomic compare-and-swap
                            uint64_t current_max = metrics_ptr->encoding_max_us.load();
                            while (encode_us > current_max && 
                                   !metrics_ptr->encoding_max_us.compare_exchange_weak(current_max, encode_us)) {
                                current_max = metrics_ptr->encoding_max_us.load();
                            }
                            
                            // Measure transport time
                            auto transport_start = std::chrono::high_resolution_clock::now();
                            
                            static int nvenc_send_counter = 0;
                            if (++nvenc_send_counter % 60 == 0) {
                                DriverLog("ProcessFrameQueue: NVENC frame sent via TransportManager, %zu bytes in %lldus", 
                                         nvenc_data.size(), encode_us);
                            }
                            // Send NVENC H.264 data with codec type 1
                            transport_ptr->SendFrame(nvenc_data, 1);
                            
                            auto transport_end = std::chrono::high_resolution_clock::now();
                            auto transport_us = std::chrono::duration_cast<std::chrono::microseconds>(transport_end - transport_start).count();
                            
                            // Update transport metrics
                            metrics_ptr->transport_frames.fetch_add(1);
                            metrics_ptr->transport_total_us.fetch_add(transport_us);
                            
                            // Update max with atomic compare-and-swap
                            current_max = metrics_ptr->transport_max_us.load();
                            while (transport_us > current_max && 
                                   !metrics_ptr->transport_max_us.compare_exchange_weak(current_max, transport_us)) {
                                current_max = metrics_ptr->transport_max_us.load();
                            }
                        }

                        processing_ptr->store(false);

                        bool queue_has_more = false;
                        {
                            std::lock_guard<std::mutex> lock(frame_queue_mutex_);
                            queue_has_more = !frame_queue_.empty();
                        }

                        if (!shutdown_ptr->load() && queue_has_more) {
                            ProcessFrameQueue();
                        }
                    } catch (const std::exception& e) {
                        processing_ptr->store(false);
                    } catch (...) {
                        processing_ptr->store(false);
                    }
                };

                lightvr::NVENCFrameData frame_data;
                frame_data.bgr_data = std::move(frame.bgr_data);
                frame_data.width = frame.width;
                frame_data.height = frame.height;
                frame_data.frame_id = frame.frame_id;

                nvenc_encoder_->EncodeFrame(std::move(frame_data), callback);
                return; // Exit loop, callback will continue processing
            } else
#endif
#if USE_H264_ENCODING
            if (use_h264_.load() && h264_encoder_ && h264_encoder_->IsRunning()) {
                static int h264_log_counter = 0;
                if (++h264_log_counter % 300 == 0) {
                    DriverLog("ProcessFrameQueue: Using H.264 encoder (FFmpeg)");
                }
                // Use H.264 encoder (FFmpeg - deprecated)
                auto* shutdown_ptr = &is_shutting_down_;
                auto* processing_ptr = &is_processing_queue_;
                auto* transport_ptr = transport_manager_;

                auto callback = [this, transport_ptr, shutdown_ptr, processing_ptr](const std::vector<uint8_t>& h264_data, uint64_t frame_id) {
                    try {
                        if (shutdown_ptr->load()) {
                            processing_ptr->store(false);
                            return;
                        }

                        if (!h264_data.empty() && transport_ptr) {
                            static int h264_send_counter = 0;
                            if (++h264_send_counter % 60 == 0) {
                                DriverLog("ProcessFrameQueue: H.264 frame sent via TransportManager, %zu bytes", h264_data.size());
                            }
                            // Send H.264 data with codec type 1
                            transport_ptr->SendFrame(h264_data, 1);
                        }

                        processing_ptr->store(false);

                        bool queue_has_more = false;
                        {
                            std::lock_guard<std::mutex> lock(frame_queue_mutex_);
                            queue_has_more = !frame_queue_.empty();
                        }

                        if (!shutdown_ptr->load() && queue_has_more) {
                            ProcessFrameQueue();
                        }
                    } catch (const std::exception& e) {
                        processing_ptr->store(false);
                    } catch (...) {
                        processing_ptr->store(false);
                    }
                };

                lightvr::H264FrameData frame_data;
                frame_data.bgr_data = std::move(frame.bgr_data);
                frame_data.width = frame.width;
                frame_data.height = frame.height;
                frame_data.frame_id = frame.frame_id;

                h264_encoder_->EncodeFrame(std::move(frame_data), callback);
                return; // Exit loop, callback will continue processing
            } else
#endif
            if (async_encoder_) {
                static int jpeg_log_counter = 0;
                if (++jpeg_log_counter % 300 == 0) {
                    DriverLog("ProcessFrameQueue: Using JPEG async encoder");
                }
                // Use JPEG encoder
                // Keep the callback side-effect free: do not recursively call back into the
                // processing loop from inside the encoder thread. That re-entry was creating
                // hard-to-debug native crashes under load and during shutdown.
                auto* shutdown_ptr = &is_shutting_down_;
                auto* processing_ptr = &is_processing_queue_;
                auto* transport_ptr = transport_manager_;
                auto* metrics_ptr = &pipeline_metrics_;
                auto encode_start = std::chrono::high_resolution_clock::now();

                const int quality_snapshot = lightvr::GLOBAL_JPEG_QUALITY; // Use global quality from video_generator.h
                auto callback = [this, transport_ptr, shutdown_ptr, processing_ptr, metrics_ptr, encode_start](const std::vector<uint8_t>& jpeg_data, uint64_t frame_id) {
                    try {
                        if (shutdown_ptr->load()) {
                            processing_ptr->store(false);
                            return;
                        }

                        if (!jpeg_data.empty() && transport_ptr) {
                            auto encode_end = std::chrono::high_resolution_clock::now();
                            auto encode_us = std::chrono::duration_cast<std::chrono::microseconds>(encode_end - encode_start).count();
                            
                            // Update encoding metrics
                            metrics_ptr->encoding_frames.fetch_add(1);
                            metrics_ptr->encoding_total_us.fetch_add(encode_us);
                            
                            // Update max with atomic compare-and-swap
                            uint64_t current_max = metrics_ptr->encoding_max_us.load();
                            while (encode_us > current_max && 
                                   !metrics_ptr->encoding_max_us.compare_exchange_weak(current_max, encode_us)) {
                                current_max = metrics_ptr->encoding_max_us.load();
                            }
                            
                            // Measure transport time
                            auto transport_start = std::chrono::high_resolution_clock::now();
                            
                            static int jpeg_send_counter = 0;
                            if (++jpeg_send_counter % 60 == 0) {
                                DriverLog("ProcessFrameQueue: JPEG frame sent via TransportManager, %zu bytes in %lldus", 
                                         jpeg_data.size(), encode_us);
                            }
                            // Send JPEG data with codec type 0
                            transport_ptr->SendFrame(jpeg_data, 0);
                            
                            auto transport_end = std::chrono::high_resolution_clock::now();
                            auto transport_us = std::chrono::duration_cast<std::chrono::microseconds>(transport_end - transport_start).count();
                            
                            // Update transport metrics
                            metrics_ptr->transport_frames.fetch_add(1);
                            metrics_ptr->transport_total_us.fetch_add(transport_us);
                            
                            // Update max with atomic compare-and-swap
                            current_max = metrics_ptr->transport_max_us.load();
                            while (transport_us > current_max && 
                                   !metrics_ptr->transport_max_us.compare_exchange_weak(current_max, transport_us)) {
                                current_max = metrics_ptr->transport_max_us.load();
                            }
                        }

                        processing_ptr->store(false);

                        bool queue_has_more = false;
                        {
                            std::lock_guard<std::mutex> lock(frame_queue_mutex_);
                            queue_has_more = !frame_queue_.empty();
                        }

                        if (!shutdown_ptr->load() && queue_has_more) {
                            ProcessFrameQueue();
                        }
                    } catch (const std::exception& e) {
                        processing_ptr->store(false);
                    } catch (...) {
                        processing_ptr->store(false);
                    }
                };

                lightvr::AsyncFrameData frame_data;
                frame_data.bgr_data = std::move(frame.bgr_data);
                frame_data.width = frame.width;
                frame_data.height = frame.height;
                frame_data.frame_id = frame.frame_id;

                async_encoder_->EncodeFrame(std::move(frame_data), callback);
                return; // Exit loop, callback will continue processing
            } else {
                static int sync_log_counter = 0;
                if (++sync_log_counter % 300 == 0) {
                    DriverLog("ProcessFrameQueue: Using synchronous JPEG encoder (fallback)");
                }
                // Fallback to synchronous encoding if async encoder not available
                lightvr::VideoGenerator videoGen;
                videoGen.SetJpegQuality(lightvr::GLOBAL_JPEG_QUALITY); // Use global quality from video_generator.h
                std::vector<uint8_t> stereo_frame = videoGen.EncodeJpegBinary(frame.bgr_data.data(), frame.width, frame.height);
                if (!stereo_frame.empty() && transport_manager_ && transport_manager_->IsRunning()) {
                    static int sync_send_counter = 0;
                    if (++sync_send_counter % 60 == 0) {
                        DriverLog("ProcessFrameQueue: Sync JPEG frame sent via TransportManager, %zu bytes", stereo_frame.size());
                    }
                    // Send via TransportManager
                    transport_manager_->SendFrame(stereo_frame, 0);
                }
                // Continue loop for next frame
            }
        }
    } catch (const std::exception& e) {
        DriverLog("ProcessFrameQueue: Exception: %s", e.what());
        is_processing_queue_.store(false);
    } catch (...) {
        DriverLog("ProcessFrameQueue: Unknown exception");
        is_processing_queue_.store(false);
    }
}

/*
void LightVRVirtualDisplay::AdjustDynamicQuality(int dropped_frames_count)
{
    // Simple dynamic quality adjustment based on dropped frames
    int current_quality = dynamic_jpeg_quality_.load();

    if (dropped_frames_count > 500) {
        // Heavy dropping - reduce quality significantly
        if (current_quality > 5) {
            dynamic_jpeg_quality_.store(5);
            async_encoder_->SetQuality(5);
        }
    } else if (dropped_frames_count > 200) {
        // Moderate dropping - reduce quality moderately
        if (current_quality > 8) {
            dynamic_jpeg_quality_.store(8);
            async_encoder_->SetQuality(8);
        }
    } else if (dropped_frames_count < 50 && current_quality < 15) {
        // Good performance - can increase quality
        int new_quality = (current_quality + 1) < 15 ? (current_quality + 1) : 15;
        dynamic_jpeg_quality_.store(new_quality);
        async_encoder_->SetQuality(dynamic_jpeg_quality_.load());
    }
}
*/

bool LightVRVirtualDisplay::GetTimeSinceLastVsync(float *pfSecondsSinceLastVsync, uint64_t *pulFrameCounter)
{
    // Provide vsync timing to help SteamVR synchronize to 90 FPS
    static auto last_vsync_time = std::chrono::steady_clock::now();
    static uint64_t frame_counter = 0;
    static bool initialized = false;
    static int log_counter = 0;
    
    auto now = std::chrono::steady_clock::now();
    
    if (!initialized) {
        last_vsync_time = now;
        initialized = true;
    }
    
    auto elapsed = std::chrono::duration<float>(now - last_vsync_time).count();
    
    // Assume 90 FPS (11.11ms per frame)
    const float target_frame_time = 1.0f / 90.0f;
    
    // Update vsync time if enough time has passed
    if (elapsed >= target_frame_time) {
        last_vsync_time = now;
        frame_counter++;
        elapsed = 0.0f; // Reset elapsed for this frame
        
        // Log vsync timing periodically
        if (++log_counter % 90 == 0) {
            DriverLog("GetTimeSinceLastVsync: Frame %llu, elapsed reset to 0.0f", frame_counter);
        }
    }
    
    if (pfSecondsSinceLastVsync) {
        *pfSecondsSinceLastVsync = elapsed;
    }
    if (pulFrameCounter) {
        *pulFrameCounter = frame_counter;
    }
    
    return true;
}

bool LightVRVirtualDisplay::CaptureTexture(vr::SharedTextureHandle_t textureHandle,
                                            std::vector<uint8_t>& bgr_data, int& width, int& height)
{
    static int capture_log_counter = 0;
    if (++capture_log_counter % 300 == 0) {
        DriverLog("CaptureTexture: Called (frame %d)", capture_log_counter);
    }
    
    try {
        if (textureHandle == 0) {
            static int null_handle_counter = 0;
            if (++null_handle_counter % 30 == 0) {
                DriverLog("CaptureTexture: Null texture handle");
            }
            return false;
        }

        // Initialize D3D11 device and context once (cached for performance)
        if (!device_initialized_) {
            DriverLog("CaptureTexture: Initializing D3D11 device");
            D3D_FEATURE_LEVEL featureLevel;
            HRESULT hr = D3D11CreateDevice(
                nullptr,
                D3D_DRIVER_TYPE_HARDWARE,
                nullptr,
                0,
                nullptr,
                0,
                D3D11_SDK_VERSION,
                &cached_device_,
                &featureLevel,
                &cached_context_
            );

            if (FAILED(hr)) {
                DriverLog("CaptureTexture: D3D11CreateDevice failed: 0x%x", hr);
                return false;
            }
            device_initialized_ = true;
            DriverLog("CaptureTexture: D3D11 device initialized successfully");
        }

        // Open shared resource
        ComPtr<ID3D11Texture2D> sharedTexture;
        HRESULT hr = cached_device_->OpenSharedResource(
            (HANDLE)(uintptr_t)textureHandle,
            __uuidof(ID3D11Texture2D),
            (void**)&sharedTexture
        );

        if (FAILED(hr) || !sharedTexture) {
            static int open_resource_counter = 0;
            if (++open_resource_counter % 30 == 0) {
                DriverLog("CaptureTexture: OpenSharedResource failed: 0x%x", hr);
            }
            return false;
        }

        // Get keyed mutex for synchronization
        ComPtr<IDXGIKeyedMutex> keyedMutex;
        hr = sharedTexture.As(&keyedMutex);
        if (FAILED(hr) || !keyedMutex) {
            static int mutex_counter = 0;
            if (++mutex_counter % 30 == 0) {
                DriverLog("CaptureTexture: Failed to get keyed mutex: 0x%x", hr);
            }
            return false;
        }

        // Acquire sync (wait for SteamVR to finish rendering) with timeout and retry logic
        const int MAX_RETRIES = 3;
        const DWORD TIMEOUTS[MAX_RETRIES] = {50, 100, 150}; // Progressive timeouts: 50ms, 100ms, 150ms
        
        for (int retry = 0; retry < MAX_RETRIES; retry++) {
            hr = keyedMutex->AcquireSync(0, TIMEOUTS[retry]);
            if (SUCCEEDED(hr)) {
                break; // Success, exit retry loop
            }
            
            // Small delay between retries
            if (retry < MAX_RETRIES - 1) {
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        }
        
        if (FAILED(hr)) {
            static int sync_counter = 0;
            if (++sync_counter % 30 == 0) {
                DriverLog("CaptureTexture: AcquireSync failed after retries: 0x%x", hr);
            }
            return false;
        }

        // Get texture description
        D3D11_TEXTURE2D_DESC desc;
        sharedTexture->GetDesc(&desc);

        static int desc_log_counter = 0;
        if (++desc_log_counter % 300 == 0) {
            DriverLog("CaptureTexture: Texture %dx%d, format %d, array size %d", desc.Width, desc.Height, desc.Format, desc.ArraySize);
        }

        // Validate texture dimensions
        if (desc.Width == 0 || desc.Height == 0 || desc.ArraySize == 0) {
            keyedMutex->ReleaseSync(0);
            static int invalid_dim_counter = 0;
            if (++invalid_dim_counter % 30 == 0) {
                DriverLog("CaptureTexture: Invalid texture dimensions: %dx%d, array %d", desc.Width, desc.Height, desc.ArraySize);
            }
            return false;
        }

        // Create or reuse staging texture for reading
        D3D11_TEXTURE2D_DESC stagingDesc = desc;
        stagingDesc.Usage = D3D11_USAGE_STAGING;
        stagingDesc.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
        stagingDesc.BindFlags = 0;
        stagingDesc.MiscFlags = 0;

        ID3D11Texture2D* stagingTexture = nullptr;
        // Check if cached texture can be reused
        if (cached_staging_texture_ && cached_width_ == static_cast<int>(desc.Width) && cached_height_ == static_cast<int>(desc.Height)) {
            stagingTexture = cached_staging_texture_.Get();
        } else {
            // Create new staging texture and cache it
            Microsoft::WRL::ComPtr<ID3D11Texture2D> newTexture;
            hr = cached_device_->CreateTexture2D(&stagingDesc, nullptr, &newTexture);
            if (FAILED(hr) || !newTexture) {
                keyedMutex->ReleaseSync(0);
                static int staging_counter = 0;
                if (++staging_counter % 30 == 0) {
                    DriverLog("CaptureTexture: CreateTexture2D failed: 0x%x", hr);
                }
                return false;
            }
            cached_staging_texture_ = newTexture;
            stagingTexture = newTexture.Get();
            cached_width_ = static_cast<int>(desc.Width);
            cached_height_ = static_cast<int>(desc.Height);
            DriverLog("CaptureTexture: Created staging texture %dx%d", desc.Width, desc.Height);
        }

        // Copy the first layer (stereo image as provided by SteamVR)
        D3D11_BOX srcBox;
        srcBox.left = 0;
        srcBox.right = desc.Width;
        srcBox.top = 0;
        srcBox.bottom = desc.Height;
        srcBox.front = 0;
        srcBox.back = 1;

        cached_context_->CopySubresourceRegion(
            stagingTexture, 0, 0, 0, 0,
            sharedTexture.Get(), 0, &srcBox
        );

        // Map the staging texture
        D3D11_MAPPED_SUBRESOURCE mappedResource;
        hr = cached_context_->Map(stagingTexture, 0, D3D11_MAP_READ, 0, &mappedResource);
        if (FAILED(hr)) {
            keyedMutex->ReleaseSync(0);
            static int map_counter = 0;
            if (++map_counter % 30 == 0) {
                DriverLog("CaptureTexture: Map failed: 0x%x", hr);
            }
            return false;
        }

        uint8_t* pData = static_cast<uint8_t*>(mappedResource.pData);
        size_t rowPitch = mappedResource.RowPitch;

        // Validate row pitch to prevent buffer overflow
        if (rowPitch < desc.Width * 4) {
            cached_context_->Unmap(stagingTexture, 0);
            keyedMutex->ReleaseSync(0);
            static int pitch_counter = 0;
            if (++pitch_counter % 30 == 0) {
                DriverLog("CaptureTexture: Invalid row pitch: %zu (expected >= %zu)", rowPitch, desc.Width * 4);
            }
            return false;
        }

        // Create BGR buffer for the entire stereo image
        // Use reduced resolution for streaming performance
        int target_width = config_.stream_width;
        int target_height = config_.stream_height;

        bgr_data.resize(target_width * target_height * 3);
        width = target_width;
        height = target_height;

        // Make a contiguous copy of the mapped resource so we can unmap and release GPU resources
        size_t src_rows = desc.Height;
        size_t src_size = rowPitch * src_rows;
        std::vector<uint8_t> src_copy;
        try {
            src_copy.resize(src_size);
            // Copy whole mapped region in one or few memcpy calls (fast)
            for (size_t row = 0; row < src_rows; ++row) {
                uint8_t* srcRowPtr = pData + row * rowPitch;
                memcpy(src_copy.data() + row * rowPitch, srcRowPtr, rowPitch);
            }
        } catch (...) {
            cached_context_->Unmap(stagingTexture, 0);
            keyedMutex->ReleaseSync(0);
            static int copy_counter = 0;
            if (++copy_counter % 30 == 0) {
                DriverLog("CaptureTexture: Memory allocation failed for src_copy");
            }
            return false;
        }

        // Unmap and release sync ASAP to reduce GPU/blocking time
        cached_context_->Unmap(stagingTexture, 0);
        keyedMutex->ReleaseSync(0);

        // Check if downsampling is needed (when source and target sizes match, skip it)
        if (desc.Width == static_cast<uint32_t>(target_width) && desc.Height == static_cast<uint32_t>(target_height)) {
            // Direct copy without downsampling - faster path
            for (int y = 0; y < height; y++) {
                uint8_t* dstRow = bgr_data.data() + y * width * 3;
                uint8_t* srcRow = src_copy.data() + static_cast<size_t>(y) * rowPitch;

                for (int x = 0; x < width; x++) {
                    uint8_t* srcPixel = srcRow + static_cast<size_t>(x) * 4; // 4 bytes per pixel in source
                    uint8_t* dstPixel = dstRow + x * 3;

                    // Copy B,G,R (ignore alpha)
                    dstPixel[0] = srcPixel[0];
                    dstPixel[1] = srcPixel[1];
                    dstPixel[2] = srcPixel[2];
                }
            }
        } else {
            // Optimized downsampling using integer math for better performance
            // Simple pixel skipping (nearest neighbor) for speed
            int x_step = desc.Width / target_width;
            int y_step = desc.Height / target_height;
            if (x_step < 1) x_step = 1;
            if (y_step < 1) y_step = 1;

            // Precompute X offsets to avoid repeated multiplication
            std::vector<size_t> x_offsets;
            x_offsets.reserve(target_width);
            for (int x = 0; x < target_width; ++x) {
                int srcX = x * x_step;
                x_offsets.push_back(static_cast<size_t>(srcX) * 4); // 4 bytes per pixel in source
            }

            for (int y = 0; y < height; y++) {
                uint8_t* dstRow = bgr_data.data() + y * width * 3;
                int srcY = y * y_step;
                uint8_t* srcRow = src_copy.data() + static_cast<size_t>(srcY) * rowPitch;

                for (int x = 0; x < width; x++) {
                    size_t srcOffset = x_offsets[x];
                    uint8_t* srcPixel = srcRow + srcOffset;
                    uint8_t* dstPixel = dstRow + x * 3;

                    // Copy B,G,R (ignore alpha)
                    dstPixel[0] = srcPixel[0];
                    dstPixel[1] = srcPixel[1];
                    dstPixel[2] = srcPixel[2];
                }
            }
        }

        static int success_counter = 0;
        if (++success_counter % 60 == 0) {
            DriverLog("CaptureTexture: Successfully captured and downsampled to %dx%d", width, height);
        }
        
        return true;
    } catch (const std::exception& e) {
        static int exception_counter = 0;
        if (++exception_counter % 30 == 0) {
            DriverLog("CaptureTexture: Exception: %s", e.what());
        }
        return false;
    } catch (...) {
        static int unknown_exception_counter = 0;
        if (++unknown_exception_counter % 30 == 0) {
            DriverLog("CaptureTexture: Unknown exception");
        }
        return false;
    }
}

void LightVRVirtualDisplay::SetTransportManager(lightvr::TransportManager* manager)
{
    transport_manager_ = manager;
}

void LightVRVirtualDisplay::InitializeAsyncEncoder()
{
    if (!async_encoder_) {
        async_encoder_ = std::make_unique<lightvr::AsyncJpegEncoder>();
        async_encoder_->SetQuality(lightvr::GLOBAL_JPEG_QUALITY); // Use global quality from video_generator.h
        async_encoder_->Start();
    }
}

#if USE_H264_ENCODING
void LightVRVirtualDisplay::InitializeH264Encoder(int width, int height)
{
    if (!h264_encoder_) {
        h264_encoder_ = std::make_unique<lightvr::H264Encoder>();
        if (h264_encoder_->Start(width, height)) {
            DriverLog("LightVRVirtualDisplay: H.264 encoder initialized for %dx%d", width, height);
        } else {
            DriverLog("LightVRVirtualDisplay: Failed to initialize H.264 encoder, falling back to JPEG");
            h264_encoder_.reset();
            use_h264_.store(false);
        }
    }
}

void LightVRVirtualDisplay::ShutdownH264Encoder()
{
    if (h264_encoder_) {
        h264_encoder_->Stop();
        h264_encoder_.reset();
        DriverLog("LightVRVirtualDisplay: H.264 encoder shutdown");
    }
}

void LightVRVirtualDisplay::SetUseH264(bool use_h264)
{
    use_h264_.store(use_h264);
    DriverLog("LightVRVirtualDisplay: H.264 encoding %s", use_h264 ? "enabled" : "disabled");
}
#endif

#if USE_NVENC_ENCODING
bool LightVRVirtualDisplay::InitializeNVENCEncoder(int width, int height)
{
    if (!nvenc_encoder_) {
        nvenc_encoder_ = std::make_unique<lightvr::NVENCEncoder>();
        if (nvenc_encoder_->Start(width, height)) {
            DriverLog("LightVRVirtualDisplay: NVENC encoder initialized for %dx%d", width, height);
            return true;
        } else {
            DriverLog("LightVRVirtualDisplay: Failed to initialize NVENC encoder: %s", nvenc_encoder_->GetLastError().c_str());
            nvenc_encoder_.reset();
            use_nvenc_.store(false);
            return false;
        }
    }
    return true;
}

void LightVRVirtualDisplay::ShutdownNVENCEncoder()
{
    if (nvenc_encoder_) {
        nvenc_encoder_->Stop();
        nvenc_encoder_.reset();
        DriverLog("LightVRVirtualDisplay: NVENC encoder shutdown");
    }
}

void LightVRVirtualDisplay::SetUseNVENC(bool use_nvenc)
{
    use_nvenc_.store(use_nvenc);
    DriverLog("LightVRVirtualDisplay: NVENC encoding %s", use_nvenc ? "enabled" : "disabled");
}
#endif

void LightVRVirtualDisplay::ShutdownAsyncEncoder()
{
    // Set shutdown flag first to prevent new callbacks
    is_shutting_down_.store(true);

#if USE_H264_ENCODING
    // Shutdown H.264 encoder first
    ShutdownH264Encoder();
#endif

    if (async_encoder_) {
        // Stop the encoder thread and wait for completion
        async_encoder_->Stop();
        
        // Clear any remaining frames in the queue
        try {
            std::lock_guard<std::mutex> lock(frame_queue_mutex_);
            while (!frame_queue_.empty()) {
                frame_queue_.pop();
            }
        } catch (...) {
            // Silently handle cleanup errors
        }
        
        async_encoder_.reset();
    }
    
    // Reset processing flag
    is_processing_queue_.store(false);
}

void LightVRVirtualDisplay::SetShuttingDown()
{
    is_shutting_down_.store(true);
}

void LightVRVirtualDisplay::SetStandbyMode(bool standby)
{
    is_standby_mode_.store(standby);
}

void LightVRVirtualDisplay::ValidateResources()
{
    // Check and reinitialize D3D11 resources if needed
    if (device_initialized_) {
        // Test if device is still valid by trying to get device context and check device state
        Microsoft::WRL::ComPtr<ID3D11DeviceContext> test_context;
        HRESULT hr = S_OK;
        
        if (cached_device_) {
            cached_device_->GetImmediateContext(&test_context);
            if (!test_context) {
                // Device context is invalid, need to reinitialize
                device_initialized_ = false;
                cached_device_.Reset();
                cached_context_.Reset();
                cached_staging_texture_.Reset();
                cached_width_ = 0;
                cached_height_ = 0;
            } else {
                // Check if device was removed (GPU driver update/reset)
                hr = cached_device_->GetDeviceRemovedReason();
                if (hr != S_OK) {
                    device_initialized_ = false;
                    cached_device_.Reset();
                    cached_context_.Reset();
                    cached_staging_texture_.Reset();
                    cached_width_ = 0;
                    cached_height_ = 0;
                }
            }
        }
    }

    // Reinitialize GDI+ if needed
    if (!lightvr::VideoGenerator::IsGDIPlusInitialized()) {
        lightvr::VideoGenerator::CheckGDIPlusHealth();
    }
}
