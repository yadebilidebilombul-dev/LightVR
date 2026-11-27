#include "protocol/wire_protocol.h"
#include "protocol/udp_reassembler.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <numeric>
#include <vector>

using namespace lightvr::protocol;

namespace {

int g_failures = 0;

void Check(bool cond, const char* msg, int line) {
    if (!cond) {
        std::fprintf(stderr, "FAIL line %d: %s\n", line, msg);
        ++g_failures;
    }
}

#define EXPECT_TRUE(x) Check((x), #x, __LINE__)

void TestHeaderRoundTripAndGoldBytes() {
    PacketHeader hdr{};
    hdr.magic = kMagic;
    hdr.version = kProtocolVersion;
    hdr.type = MsgType::VideoFrame;
    hdr.subType = static_cast<uint8_t>(VideoCodec::H264);
    hdr.flags = kVideoFlagKeyframe | kVideoFlagCsd;
    hdr.fragIndex = 1;
    hdr.fragCount = 3;
    hdr.fragSize = 512;
    hdr.seq = 0x11223344u;
    hdr.totalSize = 3248u;
    hdr.sessionId = 0xAABBCCDDu;
    hdr.timestampUs = 0x0102030405060708ULL;

    uint8_t raw[kHeaderSize]{};
    EXPECT_TRUE(EncodeHeader(hdr, raw, sizeof(raw)));
    // Magic LE = 0x56, 0x4C
    EXPECT_TRUE(raw[0] == 0x56 && raw[1] == 0x4C);
    EXPECT_TRUE(raw[2] == 2);
    EXPECT_TRUE(raw[3] == 3);
    EXPECT_TRUE(raw[4] == 1);
    EXPECT_TRUE(raw[5] == 3);

    PacketHeader decoded{};
    EXPECT_TRUE(DecodeHeader(raw, sizeof(raw), decoded));
    EXPECT_TRUE(decoded.magic == kMagic);
    EXPECT_TRUE(decoded.version == kProtocolVersion);
    EXPECT_TRUE(decoded.type == MsgType::VideoFrame);
    EXPECT_TRUE(decoded.subType == static_cast<uint8_t>(VideoCodec::H264));
    EXPECT_TRUE(decoded.flags == (kVideoFlagKeyframe | kVideoFlagCsd));
    EXPECT_TRUE(decoded.fragIndex == 1);
    EXPECT_TRUE(decoded.fragCount == 3);
    EXPECT_TRUE(decoded.fragSize == 512);
    EXPECT_TRUE(decoded.seq == 0x11223344u);
    EXPECT_TRUE(decoded.totalSize == 3248u);
    EXPECT_TRUE(decoded.sessionId == 0xAABBCCDDu);
    EXPECT_TRUE(decoded.timestampUs == 0x0102030405060708ULL);

    // Invalid magic rejected
    raw[0] = 0x00;
    EXPECT_TRUE(!DecodeHeader(raw, sizeof(raw), decoded));
}

void TestPayloadRoundTrips() {
    // Hello
    HelloPayload hp{};
    hp.screenWidth = 2400;
    hp.screenHeight = 1080;
    hp.refreshRateHz = 90;
    hp.transportKind = TransportKind::UsbNcm;
    hp.codecMask = kCodecMaskH264 | kCodecMaskJpeg;
    hp.maxBitrateKbps = 35000;
    hp.clientNonce = 0x12345678u;

    std::vector<uint8_t> buf;
    EXPECT_TRUE(EncodeHello(hp, buf) && buf.size() == kHelloPayloadSize);
    HelloPayload hpOut{};
    EXPECT_TRUE(DecodeHello(buf.data(), buf.size(), hpOut));
    EXPECT_TRUE(hpOut.screenWidth == 2400 && hpOut.screenHeight == 1080);
    EXPECT_TRUE(hpOut.refreshRateHz == 90);
    EXPECT_TRUE(hpOut.transportKind == TransportKind::UsbNcm);
    EXPECT_TRUE(hpOut.clientNonce == 0x12345678u);

    // StreamConfig
    StreamConfigPayload sc{};
    sc.streamWidth = 2400;
    sc.streamHeight = 1080;
    sc.targetFps = 90;
    sc.activeCodec = VideoCodec::H264;
    sc.activeTransport = TransportKind::UsbAdb;
    sc.bitrateKbps = 30000;
    sc.ipdMm = 64.5f;
    EXPECT_TRUE(EncodeStreamConfig(sc, buf) && buf.size() == kStreamConfigPayloadSize);
    StreamConfigPayload scOut{};
    EXPECT_TRUE(DecodeStreamConfig(buf.data(), buf.size(), scOut));
    EXPECT_TRUE(scOut.streamWidth == 2400 && scOut.streamHeight == 1080);
    EXPECT_TRUE(scOut.activeCodec == VideoCodec::H264);
    EXPECT_TRUE(scOut.activeTransport == TransportKind::UsbAdb);
    EXPECT_TRUE(std::fabs(scOut.ipdMm - 64.5f) < 1e-5f);

    // ImuPose
    ImuPosePayload imu{};
    imu.qw = 0.7071f; imu.qx = 0.0f; imu.qy = 0.7071f; imu.qz = 0.0f;
    imu.gx = 0.12f; imu.gy = -0.34f; imu.gz = 1.56f;
    imu.ax = 0.1f; imu.ay = 9.81f; imu.az = -0.2f;
    imu.sensorTimestampNs = 9876543210123ULL;
    EXPECT_TRUE(EncodeImuPose(imu, buf) && buf.size() == kImuPosePayloadSize);
    ImuPosePayload imuOut{};
    EXPECT_TRUE(DecodeImuPose(buf.data(), buf.size(), imuOut));
    EXPECT_TRUE(std::fabs(imuOut.qw - 0.7071f) < 1e-5f);
    EXPECT_TRUE(std::fabs(imuOut.gy + 0.34f) < 1e-5f);
    EXPECT_TRUE(std::fabs(imuOut.ay - 9.81f) < 1e-5f);
    EXPECT_TRUE(imuOut.sensorTimestampNs == 9876543210123ULL);

    // IdrRequest & DiscoveryBeacon
    IdrRequestPayload idr{42u, static_cast<uint32_t>(IdrReason::PacketLoss)};
    EXPECT_TRUE(EncodeIdrRequest(idr, buf));
    IdrRequestPayload idrOut{};
    EXPECT_TRUE(DecodeIdrRequest(buf.data(), buf.size(), idrOut));
    EXPECT_TRUE(idrOut.lastGoodSeq == 42u && idrOut.reason == 1u);

    DiscoveryBeaconPayload beacon{4050, 4048, 2, kBeaconFlagNvencReady, 2400, 1080};
    EXPECT_TRUE(EncodeDiscoveryBeacon(beacon, buf));
    DiscoveryBeaconPayload beaconOut{};
    EXPECT_TRUE(DecodeDiscoveryBeacon(buf.data(), buf.size(), beaconOut));
    EXPECT_TRUE(beaconOut.pcUdpPort == 4050 && beaconOut.flags == kBeaconFlagNvencReady);
    EXPECT_TRUE(beaconOut.suggestedStreamWidth == 2400 && beaconOut.suggestedStreamHeight == 1080);
}

void TestUdpFragmentationOutOfOrderAndLoss() {
    std::vector<uint8_t> payload(4500);
    for (size_t i = 0; i < payload.size(); ++i) {
        payload[i] = static_cast<uint8_t>((i * 37 + 13) & 0xFF);
    }

    PacketHeader base{};
    base.type = MsgType::VideoFrame;
    base.subType = static_cast<uint8_t>(VideoCodec::H264);
    base.flags = kVideoFlagKeyframe;
    base.seq = 10;
    base.sessionId = 777;
    base.timestampUs = 123456;

    std::vector<std::vector<uint8_t>> dgrams;
    EXPECT_TRUE(FragmentForUdp(base, payload.data(), payload.size(), dgrams));
    EXPECT_TRUE(dgrams.size() == 4); // 1368*3 + 396 = 4500

    UdpReassembler reasm;
    ReassembledPacket out{};
    bool dropped = false;
    uint32_t droppedSeq = 0;

    // Deliver fragments out of order (3, 1, 0, 2) + duplicate 1
    EXPECT_TRUE(!reasm.PushDatagram(dgrams[3].data(), dgrams[3].size(), 100, out, dropped, droppedSeq));
    EXPECT_TRUE(!reasm.PushDatagram(dgrams[1].data(), dgrams[1].size(), 100, out, dropped, droppedSeq));
    EXPECT_TRUE(!reasm.PushDatagram(dgrams[1].data(), dgrams[1].size(), 100, out, dropped, droppedSeq));
    EXPECT_TRUE(!reasm.PushDatagram(dgrams[0].data(), dgrams[0].size(), 100, out, dropped, droppedSeq));
    EXPECT_TRUE(reasm.PushDatagram(dgrams[2].data(), dgrams[2].size(), 101, out, dropped, droppedSeq));
    EXPECT_TRUE(out.payload == payload);
    EXPECT_TRUE(out.header.seq == 10 && out.header.flags == kVideoFlagKeyframe);
    EXPECT_TRUE(!dropped);

    // Partial frame 11 followed by complete frame 12 -> triggers droppedPriorIncomplete
    PacketHeader f11 = base;
    f11.seq = 11;
    std::vector<std::vector<uint8_t>> d11;
    EXPECT_TRUE(FragmentForUdp(f11, payload.data(), payload.size(), d11));
    EXPECT_TRUE(!reasm.PushDatagram(d11[0].data(), d11[0].size(), 110, out, dropped, droppedSeq));

    PacketHeader f12 = base;
    f12.seq = 12;
    f12.flags = 0;
    std::vector<std::vector<uint8_t>> d12;
    EXPECT_TRUE(FragmentForUdp(f12, payload.data(), 500, d12));
    EXPECT_TRUE(reasm.PushDatagram(d12[0].data(), d12[0].size(), 120, out, dropped, droppedSeq));
    EXPECT_TRUE(out.droppedPriorIncomplete && out.lastDroppedSeq == 11);
    EXPECT_TRUE(out.payload.size() == 500);
}

void TestStreamDimensionsAndTcpWrap() {
    auto d1 = ComputeStreamDimensions(1080, 2400, 1.0f);
    EXPECT_TRUE(d1.width == 2400 && d1.height == 1080);

    auto d2 = ComputeStreamDimensions(2400, 1080, 0.75f);
    EXPECT_TRUE(d2.width == 1800 && d2.height == 808);
    EXPECT_TRUE(d2.width % 8 == 0 && d2.height % 8 == 0);

    auto d3 = ComputeStreamDimensions(2400, 1080, 1.0f, 1920, 960);
    EXPECT_TRUE(d3.width == 1920 && d3.height == 960);

    std::vector<uint8_t> tcpFrame;
    PacketHeader h{};
    h.type = MsgType::VideoFrame;
    h.subType = static_cast<uint8_t>(VideoCodec::H264);
    h.seq = 1;
    uint8_t sample[4] = {0xDE, 0xAD, 0xBE, 0xEF};
    EXPECT_TRUE(BuildTcpFrame(h, sample, sizeof(sample), tcpFrame));
    EXPECT_TRUE(tcpFrame.size() == 4 + kHeaderSize + 4);
    EXPECT_TRUE(ReadU32LE(tcpFrame.data()) == kHeaderSize + 4);

    EXPECT_TRUE(TransportPriority(TransportKind::UsbNcm) > TransportPriority(TransportKind::UsbAdb));
    EXPECT_TRUE(TransportPriority(TransportKind::UsbAdb) > TransportPriority(TransportKind::WifiUdp));
}

} // namespace

int main() {
    TestHeaderRoundTripAndGoldBytes();
    TestPayloadRoundTrips();
    TestUdpFragmentationOutOfOrderAndLoss();
    TestStreamDimensionsAndTcpWrap();

    if (g_failures > 0) {
        std::fprintf(stderr, "TOTAL FAILURES: %d\n", g_failures);
        return 1;
    }
    std::printf("All LightVR protocol tests passed!\n");
    return 0;
}
