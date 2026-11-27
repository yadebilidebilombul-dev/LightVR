package com.iwantriker.lightvr_agent.protocol

import java.nio.ByteBuffer
import java.nio.ByteOrder
import kotlin.math.max
import kotlin.math.min

object WireProtocol {
    const val MAGIC: Int = 0x4C56
    const val PROTOCOL_VERSION: Int = 2
    const val HEADER_SIZE: Int = 32

    const val DEFAULT_DISCOVERY_PORT: Int = 4049
    const val DEFAULT_UDP_PORT: Int = 4050
    const val DEFAULT_ADB_TCP_PORT: Int = 4048
    const val DEFAULT_VO_MIRROR_PORT: Int = 8377

    const val UDP_MAX_CHUNK_SIZE: Int = 1368
    const val MAX_FRAME_BYTES: Int = 8 * 1024 * 1024
    const val MAX_FRAG_COUNT: Int = 8192

    const val MSG_HELLO: Int = 1
    const val MSG_STREAM_CONFIG: Int = 2
    const val MSG_VIDEO_FRAME: Int = 3
    const val MSG_IMU_POSE: Int = 4
    const val MSG_CONTROL: Int = 5
    const val MSG_HEARTBEAT: Int = 6
    const val MSG_IDR_REQUEST: Int = 7
    const val MSG_DISCOVERY_BEACON: Int = 8

    const val TRANSPORT_UNKNOWN: Int = 0
    const val TRANSPORT_USB_NCM: Int = 1
    const val TRANSPORT_USB_ADB: Int = 2
    const val TRANSPORT_WIFI_UDP: Int = 3

    const val CODEC_UNKNOWN: Int = 0
    const val CODEC_H264: Int = 1
    const val CODEC_JPEG: Int = 2

    const val CONTROL_RECENTER: Int = 1
    const val CONTROL_SET_IPD: Int = 2
    const val CONTROL_PREFER_CODEC: Int = 3
    const val CONTROL_DISCONNECT: Int = 4

    const val IDR_REASON_PACKET_LOSS: Int = 1
    const val IDR_REASON_DECODER_INIT: Int = 2
    const val IDR_REASON_TRANSPORT_SWITCH: Int = 3

    const val CODEC_MASK_H264: Int = 0x01
    const val CODEC_MASK_JPEG: Int = 0x02

    const val VIDEO_FLAG_KEYFRAME: Int = 0x01
    const val VIDEO_FLAG_CSD: Int = 0x02

    const val HELLO_PAYLOAD_SIZE: Int = 24
    const val STREAM_CONFIG_PAYLOAD_SIZE: Int = 32
    const val IMU_POSE_PAYLOAD_SIZE: Int = 48
    const val CONTROL_PAYLOAD_SIZE: Int = 16
    const val HEARTBEAT_PAYLOAD_SIZE: Int = 24
    const val IDR_REQUEST_PAYLOAD_SIZE: Int = 8
    const val DISCOVERY_BEACON_PAYLOAD_SIZE: Int = 16

    data class PacketHeader(
        val magic: Int = MAGIC,
        val version: Int = PROTOCOL_VERSION,
        val type: Int = MSG_HELLO,
        val subType: Int = 0,
        val flags: Int = 0,
        val fragIndex: Int = 0,
        val fragCount: Int = 1,
        val fragSize: Int = 0,
        val seq: Long = 0,
        val totalSize: Int = 0,
        val sessionId: Long = 0,
        val timestampUs: Long = 0
    )

    data class HelloPayload(
        val screenWidth: Int,
        val screenHeight: Int,
        val refreshRateHz: Int,
        val transportKind: Int,
        val codecMask: Int = CODEC_MASK_H264 or CODEC_MASK_JPEG,
        val maxBitrateKbps: Int = 0,
        val clientNonce: Long = 0,
        val reserved: Int = 0
    )

    data class StreamConfigPayload(
        val streamWidth: Int,
        val streamHeight: Int,
        val targetFps: Int,
        val activeCodec: Int,
        val activeTransport: Int,
        val bitrateKbps: Int,
        val ipdMm: Float
    )

    data class ImuPosePayload(
        val qw: Float,
        val qx: Float,
        val qy: Float,
        val qz: Float,
        val gx: Float,
        val gy: Float,
        val gz: Float,
        val ax: Float,
        val ay: Float,
        val az: Float,
        val sensorTimestampNs: Long
    )

    data class ControlPayload(
        val action: Int,
        val f0: Float = 0f,
        val f1: Float = 0f,
        val u0: Int = 0
    )

    data class HeartbeatPayload(
        val echoTimestampUs: Long,
        val rxFpsX100: Int,
        val decodedFpsX100: Int,
        val droppedFrames: Int,
        val kbps: Int
    )

    data class IdrRequestPayload(
        val lastGoodSeq: Long,
        val reason: Int
    )

    data class DiscoveryBeaconPayload(
        val pcUdpPort: Int,
        val adbTcpPort: Int,
        val driverVersion: Int,
        val flags: Int,
        val suggestedStreamWidth: Int,
        val suggestedStreamHeight: Int
    )

    fun writeHeader(hdr: PacketHeader, dst: ByteArray, offset: Int = 0) {
        val bb = ByteBuffer.wrap(dst, offset, HEADER_SIZE).order(ByteOrder.LITTLE_ENDIAN)
        bb.putShort(hdr.magic.toShort())
        bb.put(hdr.version.toByte())
        bb.put(hdr.type.toByte())
        bb.put(hdr.subType.toByte())
        bb.put(hdr.flags.toByte())
        bb.putShort(hdr.fragIndex.toShort())
        bb.putShort(hdr.fragCount.toShort())
        bb.putShort(hdr.fragSize.toShort())
        bb.putInt(hdr.seq.toInt())
        bb.putInt(hdr.totalSize)
        bb.putInt(hdr.sessionId.toInt())
        bb.putLong(hdr.timestampUs)
    }

    fun decodeHeader(src: ByteArray, length: Int = src.size, offset: Int = 0): PacketHeader? {
        if (length < HEADER_SIZE || offset + HEADER_SIZE > src.size) return null
        val bb = ByteBuffer.wrap(src, offset, HEADER_SIZE).order(ByteOrder.LITTLE_ENDIAN)
        val magic = bb.short.toInt() and 0xFFFF
        val version = bb.get().toInt() and 0xFF
        if (magic != MAGIC || version != PROTOCOL_VERSION) return null

        val msgType = bb.get().toInt() and 0xFF
        if (msgType < MSG_HELLO || msgType > MSG_DISCOVERY_BEACON) return null

        val subType = bb.get().toInt() and 0xFF
        val flags = bb.get().toInt() and 0xFF
        val fragIndex = bb.short.toInt() and 0xFFFF
        val fragCount = bb.short.toInt() and 0xFFFF
        val fragSize = bb.short.toInt() and 0xFFFF
        val seq = bb.int.toLong() and 0xFFFFFFFFL
        val totalSize = bb.int
        val sessionId = bb.int.toLong() and 0xFFFFFFFFL
        val timestampUs = bb.long

        if (fragCount <= 0 || fragCount > MAX_FRAG_COUNT) return null
        if (fragIndex >= fragCount) return null
        if (totalSize < 0 || totalSize > MAX_FRAME_BYTES) return null

        return PacketHeader(
            magic = magic,
            version = version,
            type = msgType,
            subType = subType,
            flags = flags,
            fragIndex = fragIndex,
            fragCount = fragCount,
            fragSize = fragSize,
            seq = seq,
            totalSize = totalSize,
            sessionId = sessionId,
            timestampUs = timestampUs
        )
    }

    fun encodeHelloPacket(hdr: PacketHeader, payload: HelloPayload): ByteArray {
        val buf = ByteArray(HEADER_SIZE + HELLO_PAYLOAD_SIZE)
        writeHeader(
            hdr.copy(
                type = MSG_HELLO,
                subType = payload.transportKind,
                fragIndex = 0,
                fragCount = 1,
                fragSize = HELLO_PAYLOAD_SIZE,
                totalSize = HELLO_PAYLOAD_SIZE
            ),
            buf,
            0
        )
        val bb = ByteBuffer.wrap(buf, HEADER_SIZE, HELLO_PAYLOAD_SIZE).order(ByteOrder.LITTLE_ENDIAN)
        bb.putInt(payload.screenWidth)
        bb.putInt(payload.screenHeight)
        bb.putShort(payload.refreshRateHz.toShort())
        bb.put(payload.transportKind.toByte())
        bb.put(payload.codecMask.toByte())
        bb.putInt(payload.maxBitrateKbps)
        bb.putInt(payload.clientNonce.toInt())
        bb.putInt(payload.reserved)
        return buf
    }

    fun decodeHello(src: ByteArray, offset: Int = 0, length: Int = src.size - offset): HelloPayload? {
        if (length < HELLO_PAYLOAD_SIZE) return null
        val bb = ByteBuffer.wrap(src, offset, HELLO_PAYLOAD_SIZE).order(ByteOrder.LITTLE_ENDIAN)
        return HelloPayload(
            screenWidth = bb.int,
            screenHeight = bb.int,
            refreshRateHz = bb.short.toInt() and 0xFFFF,
            transportKind = bb.get().toInt() and 0xFF,
            codecMask = bb.get().toInt() and 0xFF,
            maxBitrateKbps = bb.int,
            clientNonce = bb.int.toLong() and 0xFFFFFFFFL,
            reserved = bb.int
        )
    }

    fun decodeStreamConfig(
        src: ByteArray,
        offset: Int = 0,
        length: Int = src.size - offset
    ): StreamConfigPayload? {
        if (length < STREAM_CONFIG_PAYLOAD_SIZE) return null
        val bb = ByteBuffer.wrap(src, offset, STREAM_CONFIG_PAYLOAD_SIZE).order(ByteOrder.LITTLE_ENDIAN)
        val w = bb.int
        val h = bb.int
        val fps = bb.short.toInt() and 0xFFFF
        val codec = bb.get().toInt() and 0xFF
        val transport = bb.get().toInt() and 0xFF
        val bitrateKbps = bb.int
        val ipdMm = bb.float
        return StreamConfigPayload(
            streamWidth = w,
            streamHeight = h,
            targetFps = fps,
            activeCodec = codec,
            activeTransport = transport,
            bitrateKbps = bitrateKbps,
            ipdMm = ipdMm
        )
    }

    // Writes IMU packet directly into a caller-owned 80-byte reusable array (zero allocations).
    fun writeImuPosePacketInto(
        dst: ByteArray,
        seq: Long,
        sessionId: Long,
        timestampUs: Long,
        qw: Float, qx: Float, qy: Float, qz: Float,
        gx: Float, gy: Float, gz: Float,
        ax: Float, ay: Float, az: Float,
        sensorTimestampNs: Long
    ) {
        val bb = ByteBuffer.wrap(dst, 0, HEADER_SIZE + IMU_POSE_PAYLOAD_SIZE).order(ByteOrder.LITTLE_ENDIAN)
        bb.putShort(MAGIC.toShort())
        bb.put(PROTOCOL_VERSION.toByte())
        bb.put(MSG_IMU_POSE.toByte())
        bb.put(0)
        bb.put(0)
        bb.putShort(0)
        bb.putShort(1)
        bb.putShort(IMU_POSE_PAYLOAD_SIZE.toShort())
        bb.putInt(seq.toInt())
        bb.putInt(IMU_POSE_PAYLOAD_SIZE)
        bb.putInt(sessionId.toInt())
        bb.putLong(timestampUs)
        bb.putFloat(qw)
        bb.putFloat(qx)
        bb.putFloat(qy)
        bb.putFloat(qz)
        bb.putFloat(gx)
        bb.putFloat(gy)
        bb.putFloat(gz)
        bb.putFloat(ax)
        bb.putFloat(ay)
        bb.putFloat(az)
        bb.putLong(sensorTimestampNs)
    }

    fun encodeControlPacket(hdr: PacketHeader, payload: ControlPayload): ByteArray {
        val buf = ByteArray(HEADER_SIZE + CONTROL_PAYLOAD_SIZE)
        writeHeader(
            hdr.copy(
                type = MSG_CONTROL,
                subType = payload.action,
                fragIndex = 0,
                fragCount = 1,
                fragSize = CONTROL_PAYLOAD_SIZE,
                totalSize = CONTROL_PAYLOAD_SIZE
            ),
            buf,
            0
        )
        val bb = ByteBuffer.wrap(buf, HEADER_SIZE, CONTROL_PAYLOAD_SIZE).order(ByteOrder.LITTLE_ENDIAN)
        bb.putInt(payload.action)
        bb.putFloat(payload.f0)
        bb.putFloat(payload.f1)
        bb.putInt(payload.u0)
        return buf
    }

    fun encodeHeartbeatPacket(hdr: PacketHeader, payload: HeartbeatPayload): ByteArray {
        val buf = ByteArray(HEADER_SIZE + HEARTBEAT_PAYLOAD_SIZE)
        writeHeader(
            hdr.copy(
                type = MSG_HEARTBEAT,
                fragIndex = 0,
                fragCount = 1,
                fragSize = HEARTBEAT_PAYLOAD_SIZE,
                totalSize = HEARTBEAT_PAYLOAD_SIZE
            ),
            buf,
            0
        )
        val bb = ByteBuffer.wrap(buf, HEADER_SIZE, HEARTBEAT_PAYLOAD_SIZE).order(ByteOrder.LITTLE_ENDIAN)
        bb.putLong(payload.echoTimestampUs)
        bb.putInt(payload.rxFpsX100)
        bb.putInt(payload.decodedFpsX100)
        bb.putInt(payload.droppedFrames)
        bb.putInt(payload.kbps)
        return buf
    }

    fun decodeHeartbeat(src: ByteArray, offset: Int = 0, length: Int = src.size - offset): HeartbeatPayload? {
        if (length < HEARTBEAT_PAYLOAD_SIZE) return null
        val bb = ByteBuffer.wrap(src, offset, HEARTBEAT_PAYLOAD_SIZE).order(ByteOrder.LITTLE_ENDIAN)
        return HeartbeatPayload(
            echoTimestampUs = bb.long,
            rxFpsX100 = bb.int,
            decodedFpsX100 = bb.int,
            droppedFrames = bb.int,
            kbps = bb.int
        )
    }

    fun encodeIdrRequestPacket(hdr: PacketHeader, payload: IdrRequestPayload): ByteArray {
        val buf = ByteArray(HEADER_SIZE + IDR_REQUEST_PAYLOAD_SIZE)
        writeHeader(
            hdr.copy(
                type = MSG_IDR_REQUEST,
                subType = payload.reason,
                fragIndex = 0,
                fragCount = 1,
                fragSize = IDR_REQUEST_PAYLOAD_SIZE,
                totalSize = IDR_REQUEST_PAYLOAD_SIZE
            ),
            buf,
            0
        )
        val bb = ByteBuffer.wrap(buf, HEADER_SIZE, IDR_REQUEST_PAYLOAD_SIZE).order(ByteOrder.LITTLE_ENDIAN)
        bb.putInt(payload.lastGoodSeq.toInt())
        bb.putInt(payload.reason)
        return buf
    }

    fun decodeDiscoveryBeacon(
        src: ByteArray,
        offset: Int = 0,
        length: Int = src.size - offset
    ): DiscoveryBeaconPayload? {
        if (length < DISCOVERY_BEACON_PAYLOAD_SIZE) return null
        val bb = ByteBuffer.wrap(src, offset, DISCOVERY_BEACON_PAYLOAD_SIZE).order(ByteOrder.LITTLE_ENDIAN)
        return DiscoveryBeaconPayload(
            pcUdpPort = bb.short.toInt() and 0xFFFF,
            adbTcpPort = bb.short.toInt() and 0xFFFF,
            driverVersion = bb.short.toInt() and 0xFFFF,
            flags = bb.short.toInt() and 0xFFFF,
            suggestedStreamWidth = bb.int,
            suggestedStreamHeight = bb.int
        )
    }

    fun wrapTcpFrame(packetWithoutLengthPrefix: ByteArray): ByteArray {
        val frame = ByteArray(4 + packetWithoutLengthPrefix.size)
        val bb = ByteBuffer.wrap(frame, 0, 4).order(ByteOrder.LITTLE_ENDIAN)
        bb.putInt(packetWithoutLengthPrefix.size)
        System.arraycopy(packetWithoutLengthPrefix, 0, frame, 4, packetWithoutLengthPrefix.size)
        return frame
    }

    fun transportPriority(kind: Int): Int = when (kind) {
        TRANSPORT_USB_NCM -> 3
        TRANSPORT_USB_ADB -> 2
        TRANSPORT_WIFI_UDP -> 1
        else -> 0
    }

    fun transportName(kind: Int): String = when (kind) {
        TRANSPORT_USB_NCM -> "USB-NCM"
        TRANSPORT_USB_ADB -> "USB-ADB"
        TRANSPORT_WIFI_UDP -> "WiFi-UDP"
        else -> "Disconnected"
    }

    fun codecName(codec: Int): String = when (codec) {
        CODEC_H264 -> "H264"
        CODEC_JPEG -> "JPEG"
        else -> "Unknown"
    }

    fun canonicalLandscape(w: Int, h: Int): Pair<Int, Int> {
        return max(w, h) to min(w, h)
    }
}
