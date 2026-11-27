package com.iwantriker.lightvr_agent.protocol

class UdpReassembler {
    data class ReassembledPacket(
        val header: WireProtocol.PacketHeader,
        val payload: ByteArray,
        val droppedPriorIncomplete: Boolean,
        val droppedSeq: Long
    )

    data class PushResult(
        val packet: ReassembledPacket? = null,
        val droppedWithoutCompletion: Boolean = false,
        val droppedSeq: Long = 0L,
        val sessionReset: Boolean = false
    )

    private class Slot {
        var inUse = false
        var seq: Long = 0L
        var sessionId: Long = 0L
        var fragCount: Int = 0
        var receivedCount: Int = 0
        var totalSize: Int = 0
        var firstSeenMs: Long = 0L
        var firstHdr: WireProtocol.PacketHeader? = null
        var buffer: ByteArray = ByteArray(0)
        var mask: BooleanArray = BooleanArray(0)
    }

    private val slots = Array(NUM_SLOTS) { Slot() }
    var activeSessionId: Long = 0L
        private set
    private var highestCompletedSeq: Long = 0L
    private var hasCompleted: Boolean = false

    fun reset() {
        for (s in slots) {
            s.inUse = false
            s.receivedCount = 0
            s.firstHdr = null
        }
        activeSessionId = 0L
        highestCompletedSeq = 0L
        hasCompleted = false
    }

    fun pushDatagram(data: ByteArray, len: Int, nowMs: Long): PushResult {
        val hdr = WireProtocol.decodeHeader(data, len, 0) ?: return PushResult()
        if (len != WireProtocol.HEADER_SIZE + hdr.fragSize) return PushResult()

        var sessionReset = false
        if (hdr.sessionId != 0L && activeSessionId != 0L && hdr.sessionId != activeSessionId) {
            reset()
            sessionReset = true
        }
        if (hdr.sessionId != 0L) {
            activeSessionId = hdr.sessionId
        }

        if (hdr.fragCount == 1) {
            if (hdr.fragSize != hdr.totalSize) return PushResult(sessionReset = sessionReset)
            val payload = ByteArray(hdr.totalSize)
            if (hdr.totalSize > 0) {
                System.arraycopy(data, WireProtocol.HEADER_SIZE, payload, 0, hdr.totalSize)
            }
            var dropped = false
            var droppedSeq = 0L
            if (hdr.type == WireProtocol.MSG_VIDEO_FRAME) {
                for (s in slots) {
                    if (s.inUse && s.seq < hdr.seq) {
                        if (s.receivedCount < s.fragCount) {
                            dropped = true
                            droppedSeq = s.seq
                        }
                        s.inUse = false
                    }
                }
                if (!hasCompleted || hdr.seq > highestCompletedSeq) {
                    highestCompletedSeq = hdr.seq
                    hasCompleted = true
                }
            }
            return PushResult(
                packet = ReassembledPacket(hdr, payload, dropped, droppedSeq),
                droppedWithoutCompletion = dropped,
                droppedSeq = droppedSeq,
                sessionReset = sessionReset
            )
        }

        if (hasCompleted && hdr.seq <= highestCompletedSeq) {
            return PushResult(sessionReset = sessionReset)
        }

        val offset = hdr.fragIndex * WireProtocol.UDP_MAX_CHUNK_SIZE
        if (hdr.fragIndex + 1 < hdr.fragCount) {
            if (hdr.fragSize != WireProtocol.UDP_MAX_CHUNK_SIZE) return PushResult(sessionReset = sessionReset)
        } else {
            if (offset + hdr.fragSize != hdr.totalSize) return PushResult(sessionReset = sessionReset)
        }
        if (offset + hdr.fragSize > hdr.totalSize) return PushResult(sessionReset = sessionReset)

        var target: Slot? = null
        for (s in slots) {
            if (s.inUse && s.seq == hdr.seq && s.sessionId == hdr.sessionId) {
                if (s.fragCount != hdr.fragCount || s.totalSize != hdr.totalSize) {
                    return PushResult(sessionReset = sessionReset)
                }
                target = s
                break
            }
        }

        var evicted = false
        var evictedSeq = 0L
        if (target == null) {
            for (s in slots) {
                if (!s.inUse) {
                    target = s
                    break
                }
            }
            if (target == null) {
                var oldest = slots[0]
                for (i in 1 until slots.size) {
                    if (slots[i].firstSeenMs < oldest.firstSeenMs) {
                        oldest = slots[i]
                    }
                }
                if (oldest.inUse && oldest.receivedCount < oldest.fragCount) {
                    evicted = true
                    evictedSeq = oldest.seq
                }
                target = oldest
            }
            target.inUse = true
            target.seq = hdr.seq
            target.sessionId = hdr.sessionId
            target.fragCount = hdr.fragCount
            target.receivedCount = 0
            target.totalSize = hdr.totalSize
            target.firstSeenMs = nowMs
            target.firstHdr = hdr
            target.buffer = ByteArray(hdr.totalSize)
            target.mask = BooleanArray(hdr.fragCount)
        }

        if (!target.mask[hdr.fragIndex]) {
            target.mask[hdr.fragIndex] = true
            target.receivedCount++
            if (hdr.fragSize > 0) {
                System.arraycopy(data, WireProtocol.HEADER_SIZE, target.buffer, offset, hdr.fragSize)
            }
        }

        if (target.receivedCount < target.fragCount) {
            return PushResult(
                droppedWithoutCompletion = evicted,
                droppedSeq = evictedSeq,
                sessionReset = sessionReset
            )
        }

        val firstHdr = target.firstHdr ?: hdr
        val outPayload = target.buffer
        target.buffer = ByteArray(0)
        target.inUse = false

        for (s in slots) {
            if (s.inUse && s.seq < hdr.seq) {
                if (s.receivedCount < s.fragCount) {
                    evicted = true
                    evictedSeq = s.seq
                }
                s.inUse = false
            }
        }
        if (!hasCompleted || hdr.seq > highestCompletedSeq) {
            highestCompletedSeq = hdr.seq
            hasCompleted = true
        }

        return PushResult(
            packet = ReassembledPacket(
                header = firstHdr.copy(
                    fragIndex = 0,
                    fragCount = 1,
                    fragSize = minOf(hdr.totalSize, 0xFFFF)
                ),
                payload = outPayload,
                droppedPriorIncomplete = evicted,
                droppedSeq = evictedSeq
            ),
            droppedWithoutCompletion = evicted,
            droppedSeq = evictedSeq,
            sessionReset = sessionReset
        )
    }

    fun expireStale(nowMs: Long, maxAgeMs: Long): Long? {
        var expiredSeq: Long? = null
        for (s in slots) {
            if (s.inUse && (nowMs - s.firstSeenMs) >= maxAgeMs) {
                if (s.receivedCount < s.fragCount) {
                    expiredSeq = s.seq
                }
                s.inUse = false
            }
        }
        return expiredSeq
    }

    companion object {
        const val NUM_SLOTS = 4
    }
}
