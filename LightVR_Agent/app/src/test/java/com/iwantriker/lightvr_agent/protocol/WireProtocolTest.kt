package com.iwantriker.lightvr_agent.protocol

import org.junit.Assert.assertArrayEquals
import org.junit.Assert.assertEquals
import org.junit.Assert.assertFalse
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import java.nio.ByteBuffer
import java.nio.ByteOrder

class WireProtocolTest {

    @Test
    fun headerRoundTripMatchesLittleEndianGoldBytes() {
        val hdr = WireProtocol.PacketHeader(
            type = WireProtocol.MSG_VIDEO_FRAME,
            subType = WireProtocol.CODEC_H264,
            flags = WireProtocol.VIDEO_FLAG_KEYFRAME or WireProtocol.VIDEO_FLAG_CSD,
            fragIndex = 1,
            fragCount = 3,
            fragSize = 512,
            seq = 0x11223344L,
            totalSize = 3248,
            sessionId = 0xAABBCCDDL,
            timestampUs = 0x0102030405060708L
        )
        val raw = ByteArray(WireProtocol.HEADER_SIZE)
        WireProtocol.writeHeader(hdr, raw)

        assertEquals(0x56, raw[0].toInt() and 0xFF)
        assertEquals(0x4C, raw[1].toInt() and 0xFF)
        assertEquals(2, raw[2].toInt() and 0xFF)
        assertEquals(WireProtocol.MSG_VIDEO_FRAME, raw[3].toInt() and 0xFF)

        val decoded = WireProtocol.decodeHeader(raw)
        assertNotNull(decoded)
        assertEquals(hdr, decoded)

        raw[0] = 0
        assertNull(WireProtocol.decodeHeader(raw))
    }

    @Test
    fun helloAndControlAndHeartbeatRoundTrip() {
        val helloPacket = WireProtocol.encodeHelloPacket(
            WireProtocol.PacketHeader(seq = 1L, sessionId = 0L, timestampUs = 5000L),
            WireProtocol.HelloPayload(
                screenWidth = 2400,
                screenHeight = 1080,
                refreshRateHz = 90,
                transportKind = WireProtocol.TRANSPORT_USB_NCM,
                maxBitrateKbps = 30000,
                clientNonce = 0x12345678L
            )
        )
        val hdr = WireProtocol.decodeHeader(helloPacket)
        assertNotNull(hdr)
        assertEquals(WireProtocol.MSG_HELLO, hdr!!.type)
        val helloOut = WireProtocol.decodeHello(
            helloPacket,
            WireProtocol.HEADER_SIZE,
            helloPacket.size - WireProtocol.HEADER_SIZE
        )
        assertNotNull(helloOut)
        assertEquals(2400, helloOut!!.screenWidth)
        assertEquals(1080, helloOut.screenHeight)
        assertEquals(WireProtocol.TRANSPORT_USB_NCM, helloOut.transportKind)
        assertEquals(0x12345678L, helloOut.clientNonce)

        val hbPacket = WireProtocol.encodeHeartbeatPacket(
            WireProtocol.PacketHeader(seq = 7L, sessionId = 99L, timestampUs = 888L),
            WireProtocol.HeartbeatPayload(
                echoTimestampUs = 1234L,
                rxFpsX100 = 8995,
                decodedFpsX100 = 8950,
                droppedFrames = 2,
                kbps = 28500
            )
        )
        val hbOut = WireProtocol.decodeHeartbeat(
            hbPacket,
            WireProtocol.HEADER_SIZE,
            hbPacket.size - WireProtocol.HEADER_SIZE
        )
        assertNotNull(hbOut)
        assertEquals(1234L, hbOut!!.echoTimestampUs)
        assertEquals(8995, hbOut.rxFpsX100)
        assertEquals(28500, hbOut.kbps)
    }

    @Test
    fun zeroAllocImuPacketMatchesLayout() {
        val buf = ByteArray(WireProtocol.HEADER_SIZE + WireProtocol.IMU_POSE_PAYLOAD_SIZE)
        WireProtocol.writeImuPosePacketInto(
            buf,
            seq = 123L,
            sessionId = 55L,
            timestampUs = 999999L,
            qw = 0.7071f, qx = 0f, qy = 0.7071f, qz = 0f,
            gx = 0.1f, gy = -0.2f, gz = 0.3f,
            ax = 0f, ay = 9.81f, az = -0.1f,
            sensorTimestampNs = 11223344556677L
        )
        val hdr = WireProtocol.decodeHeader(buf)
        assertNotNull(hdr)
        assertEquals(WireProtocol.MSG_IMU_POSE, hdr!!.type)
        assertEquals(123L, hdr.seq)
        assertEquals(55L, hdr.sessionId)
        assertEquals(WireProtocol.IMU_POSE_PAYLOAD_SIZE, hdr.totalSize)

        val bb = ByteBuffer.wrap(buf, WireProtocol.HEADER_SIZE, WireProtocol.IMU_POSE_PAYLOAD_SIZE)
            .order(ByteOrder.LITTLE_ENDIAN)
        assertEquals(0.7071f, bb.float, 1e-5f)
        assertEquals(0f, bb.float, 1e-5f)
        assertEquals(0.7071f, bb.float, 1e-5f)
        assertEquals(0f, bb.float, 1e-5f)
        assertEquals(0.1f, bb.float, 1e-5f)
        assertEquals(-0.2f, bb.float, 1e-5f)
        assertEquals(0.3f, bb.float, 1e-5f)
        assertEquals(0f, bb.float, 1e-5f)
        assertEquals(9.81f, bb.float, 1e-5f)
        assertEquals(-0.1f, bb.float, 1e-5f)
        assertEquals(11223344556677L, bb.long)
    }

    @Test
    fun udpReassemblerHandlesOutOfOrderAndDetectsLoss() {
        val payload = ByteArray(3200) { ((it * 29 + 7) and 0xFF).toByte() }
        val chunkSize = WireProtocol.UDP_MAX_CHUNK_SIZE
        val fragCount = 3 // 1368 + 1368 + 464 = 3200

        fun makeFrag(idx: Int, seq: Long, sessionId: Long = 42L): ByteArray {
            val offset = idx * chunkSize
            val len = minOf(chunkSize, payload.size - offset)
            val dgram = ByteArray(WireProtocol.HEADER_SIZE + len)
            WireProtocol.writeHeader(
                WireProtocol.PacketHeader(
                    type = WireProtocol.MSG_VIDEO_FRAME,
                    subType = WireProtocol.CODEC_H264,
                    flags = WireProtocol.VIDEO_FLAG_KEYFRAME,
                    fragIndex = idx,
                    fragCount = fragCount,
                    fragSize = len,
                    seq = seq,
                    totalSize = payload.size,
                    sessionId = sessionId,
                    timestampUs = 5000L
                ),
                dgram
            )
            System.arraycopy(payload, offset, dgram, WireProtocol.HEADER_SIZE, len)
            return dgram
        }

        val reasm = UdpReassembler()
        assertNull(reasm.pushDatagram(makeFrag(2, 10L), WireProtocol.HEADER_SIZE + (3200 - 2 * chunkSize), 100L).packet)
        val f0 = makeFrag(0, 10L)
        assertNull(reasm.pushDatagram(f0, f0.size, 101L).packet)
        val f1 = makeFrag(1, 10L)
        val res = reasm.pushDatagram(f1, f1.size, 102L)
        assertNotNull(res.packet)
        assertFalse(res.droppedWithoutCompletion)
        assertArrayEquals(payload, res.packet!!.payload)

        // Incomplete seq 11 then single-packet seq 12 detects drop
        assertNull(reasm.pushDatagram(f0.apply {
            WireProtocol.writeHeader(
                WireProtocol.PacketHeader(
                    type = WireProtocol.MSG_VIDEO_FRAME,
                    subType = WireProtocol.CODEC_H264,
                    fragIndex = 0,
                    fragCount = 3,
                    fragSize = chunkSize,
                    seq = 11L,
                    totalSize = payload.size,
                    sessionId = 42L
                ),
                this
            )
        }, f0.size, 110L).packet)

        val single12 = ByteArray(WireProtocol.HEADER_SIZE + 100)
        WireProtocol.writeHeader(
            WireProtocol.PacketHeader(
                type = WireProtocol.MSG_VIDEO_FRAME,
                subType = WireProtocol.CODEC_H264,
                fragIndex = 0,
                fragCount = 1,
                fragSize = 100,
                seq = 12L,
                totalSize = 100,
                sessionId = 42L
            ),
            single12
        )
        val res12 = reasm.pushDatagram(single12, single12.size, 120L)
        assertNotNull(res12.packet)
        assertTrue(res12.droppedWithoutCompletion)
        assertEquals(11L, res12.droppedSeq)
    }

    @Test
    fun canonicalLandscapePreservesLandscapeOrientation() {
        assertEquals(2400 to 1080, WireProtocol.canonicalLandscape(1080, 2400))
        assertEquals(2400 to 1080, WireProtocol.canonicalLandscape(2400, 1080))
        assertTrue(
            WireProtocol.transportPriority(WireProtocol.TRANSPORT_USB_NCM) >
                WireProtocol.transportPriority(WireProtocol.TRANSPORT_USB_ADB)
        )
    }
}
