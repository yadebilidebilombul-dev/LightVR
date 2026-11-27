#pragma once

#include <cstdint>
#include <cstddef>
#include <vector>

namespace lightvr::protocol {

constexpr uint16_t kMagic = 0x4C56; // 'LV'
constexpr uint8_t kProtocolVersion = 2;
constexpr size_t kHeaderSize = 32;

constexpr uint16_t kDefaultDiscoveryPort = 4049;
constexpr uint16_t kDefaultUdpPort = 4050;
constexpr uint16_t kDefaultAdbTcpPort = 4048;
constexpr uint16_t kDefaultVoMirrorPort = 8377;

constexpr size_t kUdpMaxChunkSize = 1368; // 32 + 1368 = 1400 bytes max datagram
constexpr size_t kMaxFrameBytes = 8 * 1024 * 1024;
constexpr uint16_t kMaxFragCount = 8192;

enum class MsgType : uint8_t {
    Hello = 1,
    StreamConfig = 2,
    VideoFrame = 3,
    ImuPose = 4,
    Control = 5,
    Heartbeat = 6,
    IdrRequest = 7,
    DiscoveryBeacon = 8,
};

enum class TransportKind : uint8_t {
    Unknown = 0,
    UsbNcm = 1,   // USB Tethering (CDC NCM / RNDIS) over UDP (highest priority)
    UsbAdb = 2,   // USB ADB forward over TCP :4048
    WifiUdp = 3,  // Wi-Fi LAN over UDP
};

enum class VideoCodec : uint8_t {
    Unknown = 0,
    H264 = 1,
    Jpeg = 2,
};

enum class ControlAction : uint8_t {
    Recenter = 1,
    SetIpd = 2,
    PreferCodec = 3,
    Disconnect = 4,
};

enum class IdrReason : uint8_t {
    PacketLoss = 1,
    DecoderInit = 2,
    TransportSwitch = 3,
};

constexpr uint8_t kCodecMaskH264 = 0x01;
constexpr uint8_t kCodecMaskJpeg = 0x02;

constexpr uint8_t kVideoFlagKeyframe = 0x01;
constexpr uint8_t kVideoFlagCsd = 0x02;

constexpr uint16_t kBeaconFlagNvencReady = 0x01;
constexpr uint16_t kBeaconFlagMfReady = 0x02;

struct PacketHeader {
    uint16_t magic = kMagic;
    uint8_t version = kProtocolVersion;
    MsgType type = MsgType::Hello;
    uint8_t subType = 0;
    uint8_t flags = 0;
    uint16_t fragIndex = 0;
    uint16_t fragCount = 1;
    uint16_t fragSize = 0;
    uint32_t seq = 0;
    uint32_t totalSize = 0;
    uint32_t sessionId = 0;
    uint64_t timestampUs = 0;
};

struct HelloPayload {
    uint32_t screenWidth = 0;
    uint32_t screenHeight = 0;
    uint16_t refreshRateHz = 90;
    TransportKind transportKind = TransportKind::WifiUdp;
    uint8_t codecMask = kCodecMaskH264 | kCodecMaskJpeg;
    uint32_t maxBitrateKbps = 0;
    uint32_t clientNonce = 0;
    uint32_t reserved = 0;
};
constexpr size_t kHelloPayloadSize = 24;

struct StreamConfigPayload {
    uint32_t streamWidth = 0;
    uint32_t streamHeight = 0;
    uint16_t targetFps = 90;
    VideoCodec activeCodec = VideoCodec::H264;
    TransportKind activeTransport = TransportKind::WifiUdp;
    uint32_t bitrateKbps = 15000;
    float ipdMm = 63.0f;
    uint32_t reserved[3] = {0, 0, 0};
};
constexpr size_t kStreamConfigPayloadSize = 32;

struct ImuPosePayload {
    float qw = 1.0f;
    float qx = 0.0f;
    float qy = 0.0f;
    float qz = 0.0f;
    float gx = 0.0f;
    float gy = 0.0f;
    float gz = 0.0f;
    float ax = 0.0f;
    float ay = 0.0f;
    float az = 0.0f;
    uint64_t sensorTimestampNs = 0;
};
constexpr size_t kImuPosePayloadSize = 48;

struct ControlPayload {
    uint32_t action = 0;
    float f0 = 0.0f;
    float f1 = 0.0f;
    uint32_t u0 = 0;
};
constexpr size_t kControlPayloadSize = 16;

struct HeartbeatPayload {
    uint64_t echoTimestampUs = 0;
    uint32_t rxFpsX100 = 0;
    uint32_t decodedFpsX100 = 0;
    uint32_t droppedFrames = 0;
    uint32_t kbps = 0;
};
constexpr size_t kHeartbeatPayloadSize = 24;

struct IdrRequestPayload {
    uint32_t lastGoodSeq = 0;
    uint32_t reason = 0;
};
constexpr size_t kIdrRequestPayloadSize = 8;

struct DiscoveryBeaconPayload {
    uint16_t pcUdpPort = kDefaultUdpPort;
    uint16_t adbTcpPort = kDefaultAdbTcpPort;
    uint16_t driverVersion = kProtocolVersion;
    uint16_t flags = 0;
    uint32_t suggestedStreamWidth = 0;
    uint32_t suggestedStreamHeight = 0;
};
constexpr size_t kDiscoveryBeaconPayloadSize = 16;

struct StreamDimensions {
    uint32_t width = 1920;
    uint32_t height = 1080;
};

// Little-endian serialization helpers
void WriteU16LE(uint8_t* dst, uint16_t v);
void WriteU32LE(uint8_t* dst, uint32_t v);
void WriteU64LE(uint8_t* dst, uint64_t v);
void WriteF32LE(uint8_t* dst, float v);

uint16_t ReadU16LE(const uint8_t* src);
uint32_t ReadU32LE(const uint8_t* src);
uint64_t ReadU64LE(const uint8_t* src);
float ReadF32LE(const uint8_t* src);

bool EncodeHeader(const PacketHeader& hdr, uint8_t* dst, size_t dstLen);
bool DecodeHeader(const uint8_t* src, size_t srcLen, PacketHeader& out);

bool EncodeHello(const HelloPayload& p, std::vector<uint8_t>& outPayload);
bool DecodeHello(const uint8_t* src, size_t srcLen, HelloPayload& out);

bool EncodeStreamConfig(const StreamConfigPayload& p, std::vector<uint8_t>& outPayload);
bool DecodeStreamConfig(const uint8_t* src, size_t srcLen, StreamConfigPayload& out);

bool EncodeImuPose(const ImuPosePayload& p, std::vector<uint8_t>& outPayload);
bool DecodeImuPose(const uint8_t* src, size_t srcLen, ImuPosePayload& out);

bool EncodeControl(const ControlPayload& p, std::vector<uint8_t>& outPayload);
bool DecodeControl(const uint8_t* src, size_t srcLen, ControlPayload& out);

bool EncodeHeartbeat(const HeartbeatPayload& p, std::vector<uint8_t>& outPayload);
bool DecodeHeartbeat(const uint8_t* src, size_t srcLen, HeartbeatPayload& out);

bool EncodeIdrRequest(const IdrRequestPayload& p, std::vector<uint8_t>& outPayload);
bool DecodeIdrRequest(const uint8_t* src, size_t srcLen, IdrRequestPayload& out);

bool EncodeDiscoveryBeacon(const DiscoveryBeaconPayload& p, std::vector<uint8_t>& outPayload);
bool DecodeDiscoveryBeacon(const uint8_t* src, size_t srcLen, DiscoveryBeaconPayload& out);

// Builds a single-packet buffer [32B Header + payload] into outPacket (reuses capacity).
bool BuildSinglePacket(
    const PacketHeader& baseHdr,
    const uint8_t* payload,
    size_t payloadLen,
    std::vector<uint8_t>& outPacket);

// Builds a length-prefixed TCP frame [4B LE bodyLen][32B Header][payload].
bool BuildTcpFrame(
    const PacketHeader& baseHdr,
    const uint8_t* payload,
    size_t payloadLen,
    std::vector<uint8_t>& outFrame);

// Computes 8-aligned landscape stream resolution from phone dimensions, scale, and optional manual overrides.
StreamDimensions ComputeStreamDimensions(
    uint32_t phoneScreenWidth,
    uint32_t phoneScreenHeight,
    float renderScale,
    uint32_t overrideWidth = 0,
    uint32_t overrideHeight = 0);

// Priority order: UsbNcm (3) > UsbAdb (2) > WifiUdp (1) > Unknown (0).
int TransportPriority(TransportKind kind);
const char* TransportKindName(TransportKind kind);
const char* VideoCodecName(VideoCodec codec);

} // namespace lightvr::protocol
