#include "wire_protocol.h"

#include <algorithm>
#include <cstring>

namespace lightvr::protocol {

void WriteU16LE(uint8_t* dst, uint16_t v) {
    dst[0] = static_cast<uint8_t>(v & 0xFFu);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

void WriteU32LE(uint8_t* dst, uint32_t v) {
    dst[0] = static_cast<uint8_t>(v & 0xFFu);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    dst[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    dst[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

void WriteU64LE(uint8_t* dst, uint64_t v) {
    for (int i = 0; i < 8; ++i) {
        dst[i] = static_cast<uint8_t>((v >> (i * 8)) & 0xFFu);
    }
}

void WriteF32LE(uint8_t* dst, float v) {
    uint32_t bits = 0;
    static_assert(sizeof(bits) == sizeof(v), "float must be 32 bits");
    std::memcpy(&bits, &v, sizeof(bits));
    WriteU32LE(dst, bits);
}

uint16_t ReadU16LE(const uint8_t* src) {
    return static_cast<uint16_t>(src[0]) |
           (static_cast<uint16_t>(src[1]) << 8);
}

uint32_t ReadU32LE(const uint8_t* src) {
    return static_cast<uint32_t>(src[0]) |
           (static_cast<uint32_t>(src[1]) << 8) |
           (static_cast<uint32_t>(src[2]) << 16) |
           (static_cast<uint32_t>(src[3]) << 24);
}

uint64_t ReadU64LE(const uint8_t* src) {
    uint64_t v = 0;
    for (int i = 0; i < 8; ++i) {
        v |= (static_cast<uint64_t>(src[i]) << (i * 8));
    }
    return v;
}

float ReadF32LE(const uint8_t* src) {
    const uint32_t bits = ReadU32LE(src);
    float v = 0.0f;
    std::memcpy(&v, &bits, sizeof(v));
    return v;
}

bool EncodeHeader(const PacketHeader& hdr, uint8_t* dst, size_t dstLen) {
    if (!dst || dstLen < kHeaderSize) return false;
    WriteU16LE(dst + 0, hdr.magic);
    dst[2] = hdr.version;
    dst[3] = static_cast<uint8_t>(hdr.type);
    dst[4] = hdr.subType;
    dst[5] = hdr.flags;
    WriteU16LE(dst + 6, hdr.fragIndex);
    WriteU16LE(dst + 8, hdr.fragCount);
    WriteU16LE(dst + 10, hdr.fragSize);
    WriteU32LE(dst + 12, hdr.seq);
    WriteU32LE(dst + 16, hdr.totalSize);
    WriteU32LE(dst + 20, hdr.sessionId);
    WriteU64LE(dst + 24, hdr.timestampUs);
    return true;
}

bool DecodeHeader(const uint8_t* src, size_t srcLen, PacketHeader& out) {
    if (!src || srcLen < kHeaderSize) return false;
    const uint16_t magic = ReadU16LE(src + 0);
    const uint8_t version = src[2];
    if (magic != kMagic || version != kProtocolVersion) return false;

    const uint8_t rawType = src[3];
    if (rawType < static_cast<uint8_t>(MsgType::Hello) ||
        rawType > static_cast<uint8_t>(MsgType::DiscoveryBeacon)) {
        return false;
    }

    out.magic = magic;
    out.version = version;
    out.type = static_cast<MsgType>(rawType);
    out.subType = src[4];
    out.flags = src[5];
    out.fragIndex = ReadU16LE(src + 6);
    out.fragCount = ReadU16LE(src + 8);
    out.fragSize = ReadU16LE(src + 10);
    out.seq = ReadU32LE(src + 12);
    out.totalSize = ReadU32LE(src + 16);
    out.sessionId = ReadU32LE(src + 20);
    out.timestampUs = ReadU64LE(src + 24);

    if (out.fragCount == 0 || out.fragCount > kMaxFragCount) return false;
    if (out.fragIndex >= out.fragCount) return false;
    if (out.totalSize > kMaxFrameBytes) return false;
    return true;
}

bool EncodeHello(const HelloPayload& p, std::vector<uint8_t>& outPayload) {
    outPayload.resize(kHelloPayloadSize);
    uint8_t* d = outPayload.data();
    WriteU32LE(d + 0, p.screenWidth);
    WriteU32LE(d + 4, p.screenHeight);
    WriteU16LE(d + 8, p.refreshRateHz);
    d[10] = static_cast<uint8_t>(p.transportKind);
    d[11] = p.codecMask;
    WriteU32LE(d + 12, p.maxBitrateKbps);
    WriteU32LE(d + 16, p.clientNonce);
    WriteU32LE(d + 20, p.reserved);
    return true;
}

bool DecodeHello(const uint8_t* src, size_t srcLen, HelloPayload& out) {
    if (!src || srcLen < kHelloPayloadSize) return false;
    out.screenWidth = ReadU32LE(src + 0);
    out.screenHeight = ReadU32LE(src + 4);
    out.refreshRateHz = ReadU16LE(src + 8);
    out.transportKind = src[10] <= static_cast<uint8_t>(TransportKind::WifiUdp)
        ? static_cast<TransportKind>(src[10])
        : TransportKind::Unknown;
    out.codecMask = src[11];
    out.maxBitrateKbps = ReadU32LE(src + 12);
    out.clientNonce = ReadU32LE(src + 16);
    out.reserved = ReadU32LE(src + 20);
    return true;
}

bool EncodeStreamConfig(const StreamConfigPayload& p, std::vector<uint8_t>& outPayload) {
    outPayload.resize(kStreamConfigPayloadSize);
    uint8_t* d = outPayload.data();
    WriteU32LE(d + 0, p.streamWidth);
    WriteU32LE(d + 4, p.streamHeight);
    WriteU16LE(d + 8, p.targetFps);
    d[10] = static_cast<uint8_t>(p.activeCodec);
    d[11] = static_cast<uint8_t>(p.activeTransport);
    WriteU32LE(d + 12, p.bitrateKbps);
    WriteF32LE(d + 16, p.ipdMm);
    WriteU32LE(d + 20, p.reserved[0]);
    WriteU32LE(d + 24, p.reserved[1]);
    WriteU32LE(d + 28, p.reserved[2]);
    return true;
}

bool DecodeStreamConfig(const uint8_t* src, size_t srcLen, StreamConfigPayload& out) {
    if (!src || srcLen < kStreamConfigPayloadSize) return false;
    out.streamWidth = ReadU32LE(src + 0);
    out.streamHeight = ReadU32LE(src + 4);
    out.targetFps = ReadU16LE(src + 8);
    out.activeCodec = src[10] <= static_cast<uint8_t>(VideoCodec::Jpeg)
        ? static_cast<VideoCodec>(src[10])
        : VideoCodec::Unknown;
    out.activeTransport = src[11] <= static_cast<uint8_t>(TransportKind::WifiUdp)
        ? static_cast<TransportKind>(src[11])
        : TransportKind::Unknown;
    out.bitrateKbps = ReadU32LE(src + 12);
    out.ipdMm = ReadF32LE(src + 16);
    out.reserved[0] = ReadU32LE(src + 20);
    out.reserved[1] = ReadU32LE(src + 24);
    out.reserved[2] = ReadU32LE(src + 28);
    return true;
}

bool EncodeImuPose(const ImuPosePayload& p, std::vector<uint8_t>& outPayload) {
    outPayload.resize(kImuPosePayloadSize);
    uint8_t* d = outPayload.data();
    WriteF32LE(d + 0, p.qw);
    WriteF32LE(d + 4, p.qx);
    WriteF32LE(d + 8, p.qy);
    WriteF32LE(d + 12, p.qz);
    WriteF32LE(d + 16, p.gx);
    WriteF32LE(d + 20, p.gy);
    WriteF32LE(d + 24, p.gz);
    WriteF32LE(d + 28, p.ax);
    WriteF32LE(d + 32, p.ay);
    WriteF32LE(d + 36, p.az);
    WriteU64LE(d + 40, p.sensorTimestampNs);
    return true;
}

bool DecodeImuPose(const uint8_t* src, size_t srcLen, ImuPosePayload& out) {
    if (!src || srcLen < kImuPosePayloadSize) return false;
    out.qw = ReadF32LE(src + 0);
    out.qx = ReadF32LE(src + 4);
    out.qy = ReadF32LE(src + 8);
    out.qz = ReadF32LE(src + 12);
    out.gx = ReadF32LE(src + 16);
    out.gy = ReadF32LE(src + 20);
    out.gz = ReadF32LE(src + 24);
    out.ax = ReadF32LE(src + 28);
    out.ay = ReadF32LE(src + 32);
    out.az = ReadF32LE(src + 36);
    out.sensorTimestampNs = ReadU64LE(src + 40);
    return true;
}

bool EncodeControl(const ControlPayload& p, std::vector<uint8_t>& outPayload) {
    outPayload.resize(kControlPayloadSize);
    uint8_t* d = outPayload.data();
    WriteU32LE(d + 0, p.action);
    WriteF32LE(d + 4, p.f0);
    WriteF32LE(d + 8, p.f1);
    WriteU32LE(d + 12, p.u0);
    return true;
}

bool DecodeControl(const uint8_t* src, size_t srcLen, ControlPayload& out) {
    if (!src || srcLen < kControlPayloadSize) return false;
    out.action = ReadU32LE(src + 0);
    out.f0 = ReadF32LE(src + 4);
    out.f1 = ReadF32LE(src + 8);
    out.u0 = ReadU32LE(src + 12);
    return true;
}

bool EncodeHeartbeat(const HeartbeatPayload& p, std::vector<uint8_t>& outPayload) {
    outPayload.resize(kHeartbeatPayloadSize);
    uint8_t* d = outPayload.data();
    WriteU64LE(d + 0, p.echoTimestampUs);
    WriteU32LE(d + 8, p.rxFpsX100);
    WriteU32LE(d + 12, p.decodedFpsX100);
    WriteU32LE(d + 16, p.droppedFrames);
    WriteU32LE(d + 20, p.kbps);
    return true;
}

bool DecodeHeartbeat(const uint8_t* src, size_t srcLen, HeartbeatPayload& out) {
    if (!src || srcLen < kHeartbeatPayloadSize) return false;
    out.echoTimestampUs = ReadU64LE(src + 0);
    out.rxFpsX100 = ReadU32LE(src + 8);
    out.decodedFpsX100 = ReadU32LE(src + 12);
    out.droppedFrames = ReadU32LE(src + 16);
    out.kbps = ReadU32LE(src + 20);
    return true;
}

bool EncodeIdrRequest(const IdrRequestPayload& p, std::vector<uint8_t>& outPayload) {
    outPayload.resize(kIdrRequestPayloadSize);
    uint8_t* d = outPayload.data();
    WriteU32LE(d + 0, p.lastGoodSeq);
    WriteU32LE(d + 4, p.reason);
    return true;
}

bool DecodeIdrRequest(const uint8_t* src, size_t srcLen, IdrRequestPayload& out) {
    if (!src || srcLen < kIdrRequestPayloadSize) return false;
    out.lastGoodSeq = ReadU32LE(src + 0);
    out.reason = ReadU32LE(src + 4);
    return true;
}

bool EncodeDiscoveryBeacon(const DiscoveryBeaconPayload& p, std::vector<uint8_t>& outPayload) {
    outPayload.resize(kDiscoveryBeaconPayloadSize);
    uint8_t* d = outPayload.data();
    WriteU16LE(d + 0, p.pcUdpPort);
    WriteU16LE(d + 2, p.adbTcpPort);
    WriteU16LE(d + 4, p.driverVersion);
    WriteU16LE(d + 6, p.flags);
    WriteU32LE(d + 8, p.suggestedStreamWidth);
    WriteU32LE(d + 12, p.suggestedStreamHeight);
    return true;
}

bool DecodeDiscoveryBeacon(const uint8_t* src, size_t srcLen, DiscoveryBeaconPayload& out) {
    if (!src || srcLen < kDiscoveryBeaconPayloadSize) return false;
    out.pcUdpPort = ReadU16LE(src + 0);
    out.adbTcpPort = ReadU16LE(src + 2);
    out.driverVersion = ReadU16LE(src + 4);
    out.flags = ReadU16LE(src + 6);
    out.suggestedStreamWidth = ReadU32LE(src + 8);
    out.suggestedStreamHeight = ReadU32LE(src + 12);
    return true;
}

bool BuildSinglePacket(
    const PacketHeader& baseHdr,
    const uint8_t* payload,
    size_t payloadLen,
    std::vector<uint8_t>& outPacket) {
    if (payloadLen > kMaxFrameBytes || payloadLen > 0xFFFFu) return false;
    if (payloadLen > 0 && !payload) return false;

    PacketHeader h = baseHdr;
    h.magic = kMagic;
    h.version = kProtocolVersion;
    h.fragIndex = 0;
    h.fragCount = 1;
    h.fragSize = static_cast<uint16_t>(payloadLen);
    h.totalSize = static_cast<uint32_t>(payloadLen);

    outPacket.resize(kHeaderSize + payloadLen);
    if (!EncodeHeader(h, outPacket.data(), kHeaderSize)) return false;
    if (payloadLen > 0) {
        std::memcpy(outPacket.data() + kHeaderSize, payload, payloadLen);
    }
    return true;
}

bool BuildTcpFrame(
    const PacketHeader& baseHdr,
    const uint8_t* payload,
    size_t payloadLen,
    std::vector<uint8_t>& outFrame) {
    if (payloadLen > kMaxFrameBytes) return false;
    if (payloadLen > 0 && !payload) return false;

    PacketHeader h = baseHdr;
    h.magic = kMagic;
    h.version = kProtocolVersion;
    h.fragIndex = 0;
    h.fragCount = 1;
    h.fragSize = payloadLen <= 0xFFFFu ? static_cast<uint16_t>(payloadLen) : 0u;
    h.totalSize = static_cast<uint32_t>(payloadLen);

    const uint32_t bodyLen = static_cast<uint32_t>(kHeaderSize + payloadLen);
    outFrame.resize(4 + bodyLen);
    WriteU32LE(outFrame.data(), bodyLen);
    if (!EncodeHeader(h, outFrame.data() + 4, kHeaderSize)) return false;
    if (payloadLen > 0) {
        std::memcpy(outFrame.data() + 4 + kHeaderSize, payload, payloadLen);
    }
    return true;
}

namespace {
uint32_t Align8(uint32_t v) {
    const uint32_t aligned = (v / 8u) * 8u;
    return std::max<uint32_t>(256u, aligned);
}
} // namespace

StreamDimensions ComputeStreamDimensions(
    uint32_t phoneScreenWidth,
    uint32_t phoneScreenHeight,
    float renderScale,
    uint32_t overrideWidth,
    uint32_t overrideHeight) {
    if (overrideWidth > 0 && overrideHeight > 0) {
        uint32_t w = std::max(overrideWidth, overrideHeight);
        uint32_t h = std::min(overrideWidth, overrideHeight);
        return {Align8(w), Align8(h)};
    }

    uint32_t landscapeW = std::max(phoneScreenWidth, phoneScreenHeight);
    uint32_t landscapeH = std::min(phoneScreenWidth, phoneScreenHeight);
    if (landscapeW == 0 || landscapeH == 0) {
        landscapeW = 1920;
        landscapeH = 1080;
    }

    const float clampedScale = std::clamp(renderScale, 0.25f, 1.5f);
    const uint32_t scaledW = static_cast<uint32_t>(static_cast<double>(landscapeW) * clampedScale + 4.0);
    const uint32_t scaledH = static_cast<uint32_t>(static_cast<double>(landscapeH) * clampedScale + 4.0);
    return {Align8(scaledW), Align8(scaledH)};
}

int TransportPriority(TransportKind kind) {
    switch (kind) {
        case TransportKind::UsbNcm: return 3;
        case TransportKind::UsbAdb: return 2;
        case TransportKind::WifiUdp: return 1;
        default: return 0;
    }
}

const char* TransportKindName(TransportKind kind) {
    switch (kind) {
        case TransportKind::UsbNcm: return "USB-NCM";
        case TransportKind::UsbAdb: return "USB-ADB";
        case TransportKind::WifiUdp: return "WiFi-UDP";
        default: return "Unknown";
    }
}

const char* VideoCodecName(VideoCodec codec) {
    switch (codec) {
        case VideoCodec::H264: return "H264";
        case VideoCodec::Jpeg: return "JPEG";
        default: return "Unknown";
    }
}

} // namespace lightvr::protocol
