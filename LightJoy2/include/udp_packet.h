#pragma once

#include <cstdint>

namespace lightjoy {

constexpr uint8_t  UDP_MAGIC_0      = 0x4C; // 'L'
constexpr uint8_t  UDP_MAGIC_1      = 0x4A; // 'J'
constexpr uint8_t  UDP_PROTO_VER    = 1;
constexpr uint16_t DEFAULT_UDP_PORT = 392;

enum class UdpStreamMode : uint8_t {
    QUAT_9D = 0,
    QUAT_6D = 1,
    RAW_CAL = 2
};

#pragma pack(push, 1)
struct UdpImuPacket {
    uint8_t  magic[2];     // 'L', 'J'
    uint8_t  version;      // UDP_PROTO_VER (1)
    uint8_t  mode;         // UdpStreamMode
    uint32_t seq;          // Monotonic sequence number
    uint32_t timestampMs;  // Firmware millis()
    float    q[4];         // Quaternion (w, x, y, z)
    float    acc[3];       // Calibrated accelerometer (m/s^2)
    float    gyr[3];       // Calibrated gyroscope (rad/s)
    float    mag[3];       // Calibrated magnetometer (uT)
    uint8_t  flags;        // bit 0: restDetected, bit 1: magDistDetected
};
#pragma pack(pop)

static_assert(sizeof(UdpImuPacket) == 65, "UdpImuPacket must be 65 bytes");

} // namespace lightjoy
