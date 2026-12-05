#pragma once

#include <cstdint>
#include <string>

namespace lightvr {

enum class CodecPreference {
    Auto = 0,
    H264 = 1,
    Jpeg = 2,
};

struct DriverConfig {
    // [driver_lightvr]
    bool enable = true;
    std::string serialNumber = "LightVR-0001";
    std::string modelNumber = "LightVR-HMD";
    bool enableControllers = false;
    float ipdMm = 73.0f;
    bool headModel = false;

    // [lightvr_display]
    int32_t windowX = 0;
    int32_t windowY = 0;
    uint32_t windowWidth = 2400;
    uint32_t windowHeight = 1080;
    uint32_t renderWidth = 1200;
    uint32_t renderHeight = 1080;
    float renderScale = 1.0f;
    uint32_t streamWidthOverride = 0;
    uint32_t streamHeightOverride = 0;
    uint32_t targetFps = 90;

    // [lightvr_stream]
    CodecPreference preferCodec = CodecPreference::Auto;
    uint32_t usbBitrateKbps = 30000;
    uint32_t wifiBitrateKbps = 15000;
    uint32_t jpegQuality = 75;
    uint16_t discoveryPort = 4049;
    uint16_t udpPort = 4050;
    uint16_t adbTcpPort = 4048;
    std::string adbExePath;
    bool enableAdbWatchdog = true;
};

// Loads DriverConfig from SteamVR settings (falling back cleanly to defaults if keys are missing).
DriverConfig LoadDriverConfig();

} // namespace lightvr
