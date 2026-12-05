#include "driver_config.h"

#include <openvr_driver.h>

#include <algorithm>
#include <cctype>
#include <cstring>

namespace lightvr {

namespace {

bool ReadBoolOr(const char* section, const char* key, bool fallback) {
    vr::EVRSettingsError err = vr::VRSettingsError_None;
    const bool v = vr::VRSettings()->GetBool(section, key, &err);
    return (err == vr::VRSettingsError_None) ? v : fallback;
}

int32_t ReadIntOr(const char* section, const char* key, int32_t fallback) {
    vr::EVRSettingsError err = vr::VRSettingsError_None;
    const int32_t v = vr::VRSettings()->GetInt32(section, key, &err);
    return (err == vr::VRSettingsError_None) ? v : fallback;
}

float ReadFloatOr(const char* section, const char* key, float fallback) {
    vr::EVRSettingsError err = vr::VRSettingsError_None;
    const float v = vr::VRSettings()->GetFloat(section, key, &err);
    return (err == vr::VRSettingsError_None) ? v : fallback;
}

std::string ReadStringOr(const char* section, const char* key, const std::string& fallback) {
    char buf[512]{};
    vr::EVRSettingsError err = vr::VRSettingsError_None;
    vr::VRSettings()->GetString(section, key, buf, sizeof(buf), &err);
    if (err == vr::VRSettingsError_None && buf[0] != '\0') {
        return std::string(buf);
    }
    return fallback;
}

CodecPreference ParseCodecPreference(std::string s) {
    for (char& ch : s) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    if (s == "h264" || s == "nvenc") return CodecPreference::H264;
    if (s == "jpeg" || s == "mjpeg") return CodecPreference::Jpeg;
    return CodecPreference::Auto;
}

} // namespace

DriverConfig LoadDriverConfig() {
    DriverConfig cfg;
    if (!vr::VRSettings()) {
        return cfg;
    }

    constexpr const char* kDriverSec = "driver_lightvr";
    constexpr const char* kDispSec = "lightvr_display";
    constexpr const char* kStreamSec = "lightvr_stream";

    cfg.enable = ReadBoolOr(kDriverSec, "enable", cfg.enable);
    cfg.serialNumber = ReadStringOr(kDriverSec, "serial_number", cfg.serialNumber);
    cfg.modelNumber = ReadStringOr(kDriverSec, "model_number", cfg.modelNumber);
    cfg.enableControllers = ReadBoolOr(kDriverSec, "enable_controllers", cfg.enableControllers);
    cfg.ipdMm = std::clamp(ReadFloatOr(kDriverSec, "ipd_mm", cfg.ipdMm), 50.0f, 80.0f);
    cfg.headModel = ReadBoolOr(kDriverSec, "head_model", cfg.headModel);

    cfg.windowX = ReadIntOr(kDispSec, "window_x", cfg.windowX);
    cfg.windowY = ReadIntOr(kDispSec, "window_y", cfg.windowY);
    cfg.windowWidth = static_cast<uint32_t>(std::max<int32_t>(640, ReadIntOr(kDispSec, "window_width", static_cast<int32_t>(cfg.windowWidth))));
    cfg.windowHeight = static_cast<uint32_t>(std::max<int32_t>(480, ReadIntOr(kDispSec, "window_height", static_cast<int32_t>(cfg.windowHeight))));
    if (cfg.windowHeight > cfg.windowWidth) {
        std::swap(cfg.windowWidth, cfg.windowHeight);
    }

    cfg.renderWidth = static_cast<uint32_t>(std::max<int32_t>(320, ReadIntOr(kDispSec, "render_width", static_cast<int32_t>(cfg.windowWidth / 2))));
    cfg.renderHeight = static_cast<uint32_t>(std::max<int32_t>(320, ReadIntOr(kDispSec, "render_height", static_cast<int32_t>(cfg.windowHeight))));
    cfg.renderScale = std::clamp(ReadFloatOr(kDispSec, "render_scale", cfg.renderScale), 0.25f, 1.5f);
    cfg.streamWidthOverride = static_cast<uint32_t>(std::max<int32_t>(0, ReadIntOr(kDispSec, "stream_width_override", 0)));
    cfg.streamHeightOverride = static_cast<uint32_t>(std::max<int32_t>(0, ReadIntOr(kDispSec, "stream_height_override", 0)));
    cfg.targetFps = static_cast<uint32_t>(std::clamp<int32_t>(ReadIntOr(kDispSec, "target_fps", static_cast<int32_t>(cfg.targetFps)), 30, 144));

    cfg.preferCodec = ParseCodecPreference(ReadStringOr(kStreamSec, "prefer_codec", "auto"));
    cfg.usbBitrateKbps = static_cast<uint32_t>(std::clamp<int32_t>(ReadIntOr(kStreamSec, "usb_bitrate_kbps", static_cast<int32_t>(cfg.usbBitrateKbps)), 2000, 100000));
    cfg.wifiBitrateKbps = static_cast<uint32_t>(std::clamp<int32_t>(ReadIntOr(kStreamSec, "wifi_bitrate_kbps", static_cast<int32_t>(cfg.wifiBitrateKbps)), 1000, 60000));
    cfg.jpegQuality = static_cast<uint32_t>(std::clamp<int32_t>(ReadIntOr(kStreamSec, "jpeg_quality", static_cast<int32_t>(cfg.jpegQuality)), 20, 95));
    cfg.discoveryPort = static_cast<uint16_t>(std::clamp<int32_t>(ReadIntOr(kStreamSec, "discovery_port", cfg.discoveryPort), 1024, 65535));
    cfg.udpPort = static_cast<uint16_t>(std::clamp<int32_t>(ReadIntOr(kStreamSec, "udp_port", cfg.udpPort), 1024, 65535));
    cfg.adbTcpPort = static_cast<uint16_t>(std::clamp<int32_t>(ReadIntOr(kStreamSec, "adb_tcp_port", cfg.adbTcpPort), 1024, 65535));
    cfg.adbExePath = ReadStringOr(kStreamSec, "adb_exe_path", "");
    cfg.enableAdbWatchdog = ReadBoolOr(kStreamSec, "enable_adb_watchdog", cfg.enableAdbWatchdog);

    return cfg;
}

} // namespace lightvr
