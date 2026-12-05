#pragma once
// ============================================================
// LightVR — ESP32 controller IMU binary UDP protocol
//
// ESP32 sends compact binary packets (no JSON, no text).
// The driver binds a UDP socket and reads whenever a new
// quaternion arrives.  If no packet arrives within kStaleMs,
// rotation falls back to identity.
//
// Packet layout (little-endian, 20 bytes):
//   [0..3]   uint32  magic   == kEsp32Magic
//   [4..7]   uint32  seq     (monotonically increasing)
//   [8..11]  float   qw
//   [12..15] float   qx
//   [16..19] float   qy
//   [20..23] float   qz
//   (optional future extension: buttons bitmask, etc.)
// ============================================================

#include <cstdint>

namespace lightvr {

static constexpr uint32_t kEsp32Magic = 0x4C565221u; // "LVR!"
static constexpr uint16_t kEsp32DefaultPort = 8890u;

#pragma pack(push, 1)
struct Esp32Packet {
    uint32_t magic;
    uint32_t seq;
    float    qw;
    float    qx;
    float    qy;
    float    qz;
    // future: uint32_t buttons; float trigger; ...
};
#pragma pack(pop)

static_assert(sizeof(Esp32Packet) == 24, "Esp32Packet size mismatch");

} // namespace lightvr
