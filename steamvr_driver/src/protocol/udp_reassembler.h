#pragma once

#include "wire_protocol.h"

#include <array>
#include <cstdint>
#include <vector>

namespace lightvr::protocol {

// Splits a payload into UDP datagrams bounded by kUdpMaxChunkSize + kHeaderSize.
bool FragmentForUdp(
    const PacketHeader& baseHdr,
    const uint8_t* payload,
    size_t payloadLen,
    std::vector<std::vector<uint8_t>>& outDatagrams);

struct ReassembledPacket {
    PacketHeader header;
    std::vector<uint8_t> payload;
    bool droppedPriorIncomplete = false;
    uint32_t lastDroppedSeq = 0;
};

class UdpReassembler {
public:
    static constexpr size_t kNumSlots = 4;

    void Reset();

    // Returns true when a complete packet is ready in `out`.
    // `droppedWithoutCompletion` is set true when an incomplete frame is evicted/superseded.
    bool PushDatagram(
        const uint8_t* data,
        size_t len,
        uint64_t nowMs,
        ReassembledPacket& out,
        bool& droppedWithoutCompletion,
        uint32_t& droppedSeq);

    // Expires incomplete slots older than maxAgeMs. Returns true if any incomplete frame expired.
    bool ExpireStale(uint64_t nowMs, uint64_t maxAgeMs, uint32_t& expiredSeq);

    uint32_t ActiveSessionId() const { return activeSessionId_; }

private:
    struct Slot {
        bool inUse = false;
        uint32_t seq = 0;
        uint32_t sessionId = 0;
        uint16_t fragCount = 0;
        uint16_t receivedCount = 0;
        uint32_t totalSize = 0;
        uint64_t firstSeenMs = 0;
        PacketHeader firstHdr{};
        std::vector<uint8_t> buffer;
        std::vector<uint8_t> receivedMask;
    };

    Slot* FindOrAllocateSlot(
        uint32_t seq,
        uint32_t sessionId,
        uint16_t fragCount,
        uint32_t totalSize,
        uint64_t nowMs,
        bool& evictedIncomplete,
        uint32_t& evictedSeq);

    std::array<Slot, kNumSlots> slots_{};
    uint32_t activeSessionId_ = 0;
    uint32_t highestCompletedSeq_ = 0;
    bool hasCompleted_ = false;
};

} // namespace lightvr::protocol
