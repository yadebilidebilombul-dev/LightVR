#include "udp_reassembler.h"

#include <algorithm>
#include <cstring>

namespace lightvr::protocol {

bool FragmentForUdp(
    const PacketHeader& baseHdr,
    const uint8_t* payload,
    size_t payloadLen,
    std::vector<std::vector<uint8_t>>& outDatagrams) {
    outDatagrams.clear();
    if (payloadLen > kMaxFrameBytes) return false;
    if (payloadLen > 0 && !payload) return false;

    const size_t totalFrags = payloadLen == 0
        ? 1
        : (payloadLen + kUdpMaxChunkSize - 1) / kUdpMaxChunkSize;
    if (totalFrags > kMaxFragCount) return false;

    outDatagrams.resize(totalFrags);
    for (size_t i = 0; i < totalFrags; ++i) {
        const size_t offset = i * kUdpMaxChunkSize;
        const size_t chunk = std::min(kUdpMaxChunkSize, payloadLen - offset);

        PacketHeader h = baseHdr;
        h.magic = kMagic;
        h.version = kProtocolVersion;
        h.fragIndex = static_cast<uint16_t>(i);
        h.fragCount = static_cast<uint16_t>(totalFrags);
        h.fragSize = static_cast<uint16_t>(chunk);
        h.totalSize = static_cast<uint32_t>(payloadLen);

        auto& dgram = outDatagrams[i];
        dgram.resize(kHeaderSize + chunk);
        if (!EncodeHeader(h, dgram.data(), kHeaderSize)) return false;
        if (chunk > 0) {
            std::memcpy(dgram.data() + kHeaderSize, payload + offset, chunk);
        }
    }
    return true;
}

void UdpReassembler::Reset() {
    for (auto& s : slots_) {
        s.inUse = false;
        s.receivedCount = 0;
    }
    activeSessionId_ = 0;
    highestCompletedSeq_ = 0;
    hasCompleted_ = false;
}

UdpReassembler::Slot* UdpReassembler::FindOrAllocateSlot(
    uint32_t seq,
    uint32_t sessionId,
    uint16_t fragCount,
    uint32_t totalSize,
    uint64_t nowMs,
    bool& evictedIncomplete,
    uint32_t& evictedSeq) {
    evictedIncomplete = false;

    for (auto& s : slots_) {
        if (s.inUse && s.seq == seq && s.sessionId == sessionId) {
            if (s.fragCount != fragCount || s.totalSize != totalSize) {
                return nullptr; // Mismatched metadata for same seq
            }
            return &s;
        }
    }

    Slot* target = nullptr;
    for (auto& s : slots_) {
        if (!s.inUse) {
            target = &s;
            break;
        }
    }
    if (!target) {
        // Evict the oldest slot (lowest seq / earliest firstSeenMs)
        target = &slots_[0];
        for (size_t i = 1; i < kNumSlots; ++i) {
            if (slots_[i].firstSeenMs < target->firstSeenMs) {
                target = &slots_[i];
            }
        }
        if (target->inUse && target->receivedCount < target->fragCount) {
            evictedIncomplete = true;
            evictedSeq = target->seq;
        }
    }

    target->inUse = true;
    target->seq = seq;
    target->sessionId = sessionId;
    target->fragCount = fragCount;
    target->receivedCount = 0;
    target->totalSize = totalSize;
    target->firstSeenMs = nowMs;
    target->buffer.resize(totalSize);
    target->receivedMask.assign(fragCount, 0);
    return target;
}

bool UdpReassembler::PushDatagram(
    const uint8_t* data,
    size_t len,
    uint64_t nowMs,
    ReassembledPacket& out,
    bool& droppedWithoutCompletion,
    uint32_t& droppedSeq) {
    droppedWithoutCompletion = false;
    droppedSeq = 0;

    PacketHeader hdr;
    if (!DecodeHeader(data, len, hdr)) return false;
    if (len != kHeaderSize + hdr.fragSize) return false;

    if (hdr.sessionId != 0 && activeSessionId_ != 0 && hdr.sessionId != activeSessionId_) {
        Reset();
    }
    if (hdr.sessionId != 0) {
        activeSessionId_ = hdr.sessionId;
    }

    // Fast path for single-packet messages
    if (hdr.fragCount == 1) {
        if (hdr.fragSize != hdr.totalSize) return false;
        out.header = hdr;
        out.payload.assign(data + kHeaderSize, data + len);
        out.droppedPriorIncomplete = false;
        if (hdr.type == MsgType::VideoFrame) {
            // Drop older incomplete video slots when a newer frame finishes
            for (auto& s : slots_) {
                if (s.inUse && s.seq < hdr.seq) {
                    if (s.receivedCount < s.fragCount) {
                        out.droppedPriorIncomplete = true;
                        out.lastDroppedSeq = s.seq;
                        droppedWithoutCompletion = true;
                        droppedSeq = s.seq;
                    }
                    s.inUse = false;
                }
            }
            if (!hasCompleted_ || hdr.seq > highestCompletedSeq_) {
                highestCompletedSeq_ = hdr.seq;
                hasCompleted_ = true;
            }
        }
        return true;
    }

    // Reject fragments for video frames older than already-completed frame
    if (hasCompleted_ && hdr.seq <= highestCompletedSeq_) {
        return false;
    }

    const size_t offset = static_cast<size_t>(hdr.fragIndex) * kUdpMaxChunkSize;
    if (hdr.fragIndex + 1 < hdr.fragCount) {
        if (hdr.fragSize != kUdpMaxChunkSize) return false;
    } else {
        if (offset + hdr.fragSize != hdr.totalSize) return false;
    }
    if (offset + hdr.fragSize > hdr.totalSize) return false;

    Slot* slot = FindOrAllocateSlot(
        hdr.seq, hdr.sessionId, hdr.fragCount, hdr.totalSize, nowMs,
        droppedWithoutCompletion, droppedSeq);
    if (!slot) return false;

    if (slot->receivedCount == 0) {
        slot->firstHdr = hdr;
    }
    if (slot->receivedMask[hdr.fragIndex] == 0) {
        slot->receivedMask[hdr.fragIndex] = 1;
        slot->receivedCount++;
        if (hdr.fragSize > 0) {
            std::memcpy(slot->buffer.data() + offset, data + kHeaderSize, hdr.fragSize);
        }
    }

    if (slot->receivedCount < slot->fragCount) {
        return false;
    }

    out.header = slot->firstHdr;
    out.header.fragIndex = 0;
    out.header.fragCount = 1;
    out.header.fragSize = static_cast<uint16_t>(std::min<uint32_t>(hdr.totalSize, 0xFFFFu));
    out.payload = std::move(slot->buffer);
    out.droppedPriorIncomplete = droppedWithoutCompletion;
    out.lastDroppedSeq = droppedSeq;

    slot->inUse = false;
    for (auto& s : slots_) {
        if (s.inUse && s.seq < hdr.seq) {
            if (s.receivedCount < s.fragCount) {
                out.droppedPriorIncomplete = true;
                out.lastDroppedSeq = s.seq;
                droppedWithoutCompletion = true;
                droppedSeq = s.seq;
            }
            s.inUse = false;
        }
    }
    if (!hasCompleted_ || hdr.seq > highestCompletedSeq_) {
        highestCompletedSeq_ = hdr.seq;
        hasCompleted_ = true;
    }
    return true;
}

bool UdpReassembler::ExpireStale(uint64_t nowMs, uint64_t maxAgeMs, uint32_t& expiredSeq) {
    bool expired = false;
    for (auto& s : slots_) {
        if (s.inUse && nowMs >= s.firstSeenMs && (nowMs - s.firstSeenMs) >= maxAgeMs) {
            if (s.receivedCount < s.fragCount) {
                expired = true;
                expiredSeq = s.seq;
            }
            s.inUse = false;
        }
    }
    return expired;
}

} // namespace lightvr::protocol
