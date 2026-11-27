#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define _WINSOCK_DEPRECATED_NO_WARNINGS
#include <winsock2.h>
#pragma comment(lib, "ws2_32.lib")
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include "lightvr_bridge_client.h"
#include "driverlog.h"

#include <algorithm>
#include <cstdlib>
#include <cmath>
#include <cstring>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace lightvr {

#ifdef _WIN32
static bool g_wsa_initialized = false;
static WSADATA g_wsa_data;
#endif

static std::string ExtractJsonStringValue(const std::string &json, const std::string &key) {
    std::string pattern = "\"" + key + "\":";
    std::size_t pos = json.find(pattern);
    if (pos == std::string::npos) return "";
    pos += pattern.size();
    while (pos < json.size() && json[pos] == ' ') ++pos;
    if (pos < json.size() && json[pos] == '"') {
        ++pos;
        std::size_t end = pos;
        while (end < json.size() && json[end] != '"') ++end;
        return json.substr(pos, end - pos);
    }
    std::size_t end = pos;
    while (end < json.size() && json[end] != ',' && json[end] != '}') ++end;
    return json.substr(pos, end - pos);
}

static std::vector<float> ExtractJsonFloatArray(const std::string &json, const std::string &key) {
    std::string pattern = "\"" + key + "\":[";
    std::size_t pos = json.find(pattern);
    if (pos == std::string::npos) return {};
    pos += pattern.size();
    std::size_t end = json.find(']', pos);
    if (end == std::string::npos) return {};
    std::string numbers = json.substr(pos, end - pos);
    std::stringstream ss(numbers);
    std::string item;
    std::vector<float> out;
    while (std::getline(ss, item, ',')) {
        if (!item.empty()) {
            char *endptr = nullptr;
            float v = std::strtof(item.c_str(), &endptr);
            if (endptr != item.c_str()) out.push_back(v);
        }
    }
    return out;
}

static std::string JsonEscape(const std::string &value) {
    std::string escaped;
    escaped.reserve(value.size());
    for (char ch : value) {
        switch (ch) {
            case '\\': escaped += "\\\\"; break;
            case '"': escaped += "\\\""; break;
            case '\n': escaped += "\\n"; break;
            case '\r': escaped += "\\r"; break;
            case '\t': escaped += "\\t"; break;
            default: escaped += ch; break;
        }
    }
    return escaped;
}

static void NormalizeQuaternion(float &x, float &y, float &z, float &w) {
    const float length = std::sqrt(x * x + y * y + z * z + w * w);
    if (length <= 0.0f) {
        x = 0.0f;
        y = 0.0f;
        z = 0.0f;
        w = 1.0f;
        return;
    }

    x /= length;
    y /= length;
    z /= length;
    w /= length;
}

// Forward declarations for in-process bridge API (implemented in LightVRBridge.cpp)
extern "C" {
    void LightVRBridge_StartBridge();
    void LightVRBridge_StopBridge();
    int LightVRBridge_GetSnapshotJson(char* outBuf, int maxLen);
    int LightVRBridge_ProcessClientResponse(const char* reqJson);
    void LightVRBridge_SetBinaryFrame(const uint8_t* frame_data, size_t frame_size);
    void LightVRBridge_SetSelectedCodec(uint8_t codec_type);
}

LightVRBridgeClient::LightVRBridgeClient() {
#ifdef _WIN32
    if (!g_wsa_initialized) {
        int result = WSAStartup(MAKEWORD(2, 2), &g_wsa_data);
        if (result == 0) {
            g_wsa_initialized = true;
            DriverLog("LightVRBridgeClient: WSA initialized successfully");
        } else {
            DriverLog("LightVRBridgeClient: WSA initialization failed with error %d", result);
            return;
        }
    }
#endif
    initialized_ = false;
    video_gen_ = std::make_unique<VideoGenerator>();
    
    // Start in-process bridge to handle IMU/UDPs and video sending
    try {
        LightVRBridge_StartBridge();
        initialized_ = true;
        DriverLog("LightVRBridgeClient: Bridge started successfully");
    } catch (const std::exception& e) {
        DriverLog("LightVRBridgeClient: Bridge initialization failed with exception: %s", e.what());
        initialized_ = false;
    } catch (...) {
        DriverLog("LightVRBridgeClient: Bridge initialization failed with unknown exception");
        initialized_ = false;
    }
}

LightVRBridgeClient::~LightVRBridgeClient() {
    // Optionally stop the in-process bridge when client is destroyed
    LightVRBridge_StopBridge();
    
#ifdef _WIN32
    if (g_wsa_initialized) {
        WSACleanup();
        g_wsa_initialized = false;
    }
#endif
}

bool LightVRBridgeClient::Refresh() {
    // Check if bridge was initialized successfully
    if (!initialized_) {
        return false;
    }

    // Use in-process bridge snapshot for direct communication (no Python backend)
    char buffer[65535] = {};
    int len = LightVRBridge_GetSnapshotJson(buffer, static_cast<int>(sizeof(buffer)));
    if (len <= 0) {
        static int no_data_count = 0;
        if (++no_data_count % 50 == 0) {
            // Log occasionally when no data received
            // DriverLog("Refresh: No data from bridge, count=%d", no_data_count);
        }
        return false;
    }
    
    // Validate JSON data
    std::string json(buffer, len);
    if (json.empty()) return false;
    
    std::string imuKey = "\"imu\"";
    std::size_t imuPos = json.find(imuKey);
    if (imuPos == std::string::npos) {
        return false;
    }

    try {
        Snapshot new_snapshot;
        {
            std::lock_guard<std::mutex> lock(snapshot_mutex_);
            new_snapshot = snapshot_;
        }
        std::string ts = ExtractJsonStringValue(json, "ts");
        if (!ts.empty()) new_snapshot.ts = std::stod(ts);

        std::vector<float> acc = ExtractJsonFloatArray(json, "acc");
        std::vector<float> gyro = ExtractJsonFloatArray(json, "gyro");
        std::vector<float> mag = ExtractJsonFloatArray(json, "mag");
        std::vector<float> rot = ExtractJsonFloatArray(json, "rot");
        std::vector<float> pose = ExtractJsonFloatArray(json, "pose");

        // Parse accelerometer, gyroscope, magnetometer (straightforward component assignment)
        if (acc.size() >= 3) {
            new_snapshot.imu.acc[0] = acc[0];
            new_snapshot.imu.acc[1] = acc[1];
            new_snapshot.imu.acc[2] = acc[2];
        }
        if (gyro.size() >= 3) {
            new_snapshot.imu.gyro[0] = gyro[0];
            new_snapshot.imu.gyro[1] = gyro[1];
            new_snapshot.imu.gyro[2] = gyro[2];
        }
        if (mag.size() >= 3) {
            new_snapshot.imu.mag[0] = mag[0];
            new_snapshot.imu.mag[1] = mag[1];
            new_snapshot.imu.mag[2] = mag[2];
        }

        // Parse rotation quaternion in ANDROID FORMAT [x, y, z, w] from Python backend
        // This quaternion is in DEVICE-RELATIVE frame (will be transformed to world-relative in hmd_device_driver.cpp)
        // Input format: [x, y, z, w] where (x,y,z) = sin(θ/2)*axis, w = cos(θ/2)
        if (rot.size() >= 3) {
            float x = rot[0];
            float y = rot[1];
            float z = rot[2];
            float w = 0.0f;
            if (rot.size() >= 4) {
                w = rot[3];
            } else {
                float wSq = 1.0f - (x * x + y * y + z * z);
                if (wSq < 0.0f) wSq = 0.0f;
                w = std::sqrt(wSq);
            }
            NormalizeQuaternion(x, y, z, w);
            new_snapshot.imu.rot[0] = x;
            new_snapshot.imu.rot[1] = y;
            new_snapshot.imu.rot[2] = z;
            new_snapshot.imu.rot[3] = w;
        }
        if (pose.size() >= 3) {
            new_snapshot.imu.pose[0] = pose[0];
            new_snapshot.imu.pose[1] = pose[1];
            new_snapshot.imu.pose[2] = pose[2];
            std::string pose_valid = ExtractJsonStringValue(json, "pose_valid");
            new_snapshot.imu.pose_valid = pose_valid.empty() || pose_valid == "true" || pose_valid == "1";
            std::string pose_t = ExtractJsonStringValue(json, "pose_t");
            if (!pose_t.empty()) new_snapshot.imu.pose_t = std::stod(pose_t);
        }

        std::string ls = ExtractJsonStringValue(json, "ls");
        std::string rs = ExtractJsonStringValue(json, "rs");
        std::string ipd = ExtractJsonStringValue(json, "ipd");
        std::string phone_ip = ExtractJsonStringValue(json, "phone_ip");

        if (!ls.empty()) new_snapshot.settings.ls = std::stof(ls);
        if (!rs.empty()) new_snapshot.settings.rs = std::stof(rs);
        if (!ipd.empty()) new_snapshot.settings.ipd = std::stoi(ipd);

        {
            std::lock_guard<std::mutex> lock(snapshot_mutex_);
            snapshot_ = new_snapshot;
            if (!phone_ip.empty()) phone_ip_ = phone_ip;

            initialized_ = true;

        }

        // Build response JSON (frames are now binary, sent separately via SetFrame)
        std::string response;
        {
            std::lock_guard<std::mutex> lock(snapshot_mutex_);
            response = "{\"ls\":" + std::to_string(snapshot_.settings.ls) +
                ",\"rs\":" + std::to_string(snapshot_.settings.rs) +
                ",\"ipd\":" + std::to_string(snapshot_.settings.ipd) + "}";
        }

        int res = LightVRBridge_ProcessClientResponse(response.c_str());

        // Send binary stereo frame directly to the bridge
        {
            std::lock_guard<std::mutex> lock(snapshot_mutex_);
            if (!snapshot_.frames.stereo.empty()) {
                LightVRBridge_SetBinaryFrame(snapshot_.frames.stereo.data(), snapshot_.frames.stereo.size());
            }
        }

        return (res == 0);
    } catch (...) {
        // Handle parsing errors gracefully
        return false;
    }
}

void LightVRBridgeClient::SetPhoneAddress(const std::string &ip) {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    phone_ip_ = ip;
}


void LightVRBridgeClient::SetFrame(const std::vector<uint8_t>& stereo) {
    try {
        std::lock_guard<std::mutex> lock(snapshot_mutex_);
        snapshot_.frames.stereo = stereo;
    } catch (const std::exception&) {
    } catch (...) {
    }
}

bool LightVRBridgeClient::SendSnapshotToPhone() {
    // This function is deprecated as we now use binary frame transmission
    // via LightVRBridge_SetBinaryFrames
    return false;
}



Snapshot LightVRBridgeClient::GetSnapshot() const {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    return snapshot_;
}

bool LightVRBridgeClient::GetCenteringRequested() const {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    return snapshot_.settings.center;
}

void LightVRBridgeClient::ClearCenteringRequested() {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    snapshot_.settings.center = false;
}

void LightVRBridgeClient::SetSelectedCodec(uint8_t codec_type) {
    // Forward to the bridge
    LightVRBridge_SetSelectedCodec(codec_type);
}

} // namespace lightvr
