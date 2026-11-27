package com.iwantriker.lightvr_agent.transport

import android.content.Context
import android.util.Log
import com.iwantriker.lightvr_agent.protocol.WireProtocol
import java.util.concurrent.Executors
import java.util.concurrent.ScheduledExecutorService
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicInteger
import java.util.concurrent.atomic.AtomicLong
import java.util.concurrent.atomic.AtomicReference
import kotlin.random.Random

class TransportClient(
    context: Context,
    private val screenWidth: Int,
    private val screenHeight: Int,
    private val refreshRateHz: Int,
    private val onStreamConfig: (WireProtocol.StreamConfigPayload) -> Unit,
    private val onVideoFrame: (hdr: WireProtocol.PacketHeader, payload: ByteArray) -> Unit,
    private val onStatusChanged: (Stats) -> Unit
) {
    data class Stats(
        val activeTransport: Int = WireProtocol.TRANSPORT_UNKNOWN,
        val activeCodec: Int = WireProtocol.CODEC_H264,
        val streamWidth: Int = 0,
        val streamHeight: Int = 0,
        val targetFps: Int = 90,
        val bitrateKbps: Int = 0,
        val rttMs: Int = 0,
        val ncmIp: String = "",
        val wifiIp: String = "",
        val adbConnected: Boolean = false
    )

    private val clientNonce = Random.nextLong(1L, 0x7FFFFFFFL)
    private val running = AtomicBoolean(false)
    private val voMirrorEnabled = AtomicBoolean(false)

    private val activeTransport = AtomicInteger(WireProtocol.TRANSPORT_UNKNOWN)
    private val activeCodec = AtomicInteger(WireProtocol.CODEC_H264)
    private val activeSessionId = AtomicLong(0L)
    private val ctrlSeq = AtomicLong(0L)
    private val lastIdrRequestMs = AtomicLong(0L)

    private val lastRxNcmMs = AtomicLong(0L)
    private val lastRxAdbMs = AtomicLong(0L)
    private val lastRxWifiMs = AtomicLong(0L)
    private val lastHelloNcmMs = AtomicLong(0L)
    private val lastHelloWifiMs = AtomicLong(0L)
    private val lastHbEchoNs = AtomicLong(0L)
    private val lastRttMs = AtomicInteger(0)

    private val lastConfig = AtomicReference<WireProtocol.StreamConfigPayload?>(null)
    private var scheduler: ScheduledExecutorService? = null

    private val udp = UdpTransport(
        context = context,
        onPacket = { kind, hdr, payload, peerIp -> handlePacket(kind, hdr, payload, peerIp) },
        onPacketLossDetected = { kind, lastGoodSeq, reason ->
            if (kind == activeTransport.get()) {
                requestIdr(lastGoodSeq, reason)
            }
        },
        onDiscoveredPc = { kind, ip, port ->
            val now = System.currentTimeMillis()
            val tracker = if (kind == WireProtocol.TRANSPORT_USB_NCM) lastHelloNcmMs else lastHelloWifiMs
            val active = activeTransport.get()
            val shouldGreet = (active == WireProtocol.TRANSPORT_UNKNOWN && now - tracker.get() >= 800L) ||
                (WireProtocol.transportPriority(kind) > WireProtocol.transportPriority(active) && now - tracker.get() >= 1000L)
            if (shouldGreet) {
                tracker.set(now)
                sendHelloOverUdp(UdpTransport.PeerTarget(ip, port, kind, now))
            }
        }
    )

    private val adbServer = AdbTcpServer(
        port = WireProtocol.DEFAULT_ADB_TCP_PORT,
        helloProvider = { buildHelloPacket(WireProtocol.TRANSPORT_USB_ADB) },
        onPacket = { hdr, payload -> handlePacket(WireProtocol.TRANSPORT_USB_ADB, hdr, payload, "127.0.0.1") },
        onConnectionState = { connected ->
            if (!connected) {
                lastRxAdbMs.set(0L)
                recomputeActiveTransport()
            }
            emitStats()
        }
    )

    fun start(manualIp: String?, voMirror: Boolean) {
        if (!running.compareAndSet(false, true)) return
        voMirrorEnabled.set(voMirror)
        udp.setManualPcIp(manualIp)
        udp.start()
        adbServer.start()

        scheduler = Executors.newSingleThreadScheduledExecutor { r ->
            Thread(r, "LightVR-TransportTick").apply { isDaemon = true }
        }.apply {
            scheduleAtFixedRate({ tick() }, 100, 500, TimeUnit.MILLISECONDS)
        }
    }

    fun stop() {
        if (!running.compareAndSet(true, false)) return
        scheduler?.shutdownNow()
        scheduler = null
        adbServer.stop()
        udp.stop()
        activeTransport.set(WireProtocol.TRANSPORT_UNKNOWN)
    }

    fun setManualIp(ip: String?) {
        udp.setManualPcIp(ip)
        udp.getAllTargets().forEach { sendHelloOverUdp(it) }
    }

    fun setVoMirrorEnabled(enabled: Boolean) {
        voMirrorEnabled.set(enabled)
    }

    fun forceReconnect() {
        lastRxNcmMs.set(0L)
        lastRxWifiMs.set(0L)
        adbServer.sendPacket(buildHelloPacket(WireProtocol.TRANSPORT_USB_ADB))
        udp.getAllTargets().forEach { sendHelloOverUdp(it) }
        recomputeActiveTransport()
    }

    fun sendRecenter() {
        val pkt = WireProtocol.encodeControlPacket(
            WireProtocol.PacketHeader(
                seq = ctrlSeq.incrementAndGet(),
                sessionId = activeSessionId.get(),
                timestampUs = System.nanoTime() / 1_000L
            ),
            WireProtocol.ControlPayload(action = WireProtocol.CONTROL_RECENTER)
        )
        sendControlToActiveOrAll(pkt)
    }

    fun sendPreferCodec(codec: Int) {
        val pkt = WireProtocol.encodeControlPacket(
            WireProtocol.PacketHeader(
                seq = ctrlSeq.incrementAndGet(),
                sessionId = activeSessionId.get(),
                timestampUs = System.nanoTime() / 1_000L
            ),
            WireProtocol.ControlPayload(action = WireProtocol.CONTROL_PREFER_CODEC, u0 = codec)
        )
        sendControlToActiveOrAll(pkt)
    }

    fun requestIdr(lastGoodSeq: Long = 0L, reason: Int = WireProtocol.IDR_REASON_PACKET_LOSS) {
        val now = System.currentTimeMillis()
        val prev = lastIdrRequestMs.get()
        if (reason == WireProtocol.IDR_REASON_PACKET_LOSS && (now - prev) < 250L) {
            return
        }
        if (!lastIdrRequestMs.compareAndSet(prev, now)) return

        val pkt = WireProtocol.encodeIdrRequestPacket(
            WireProtocol.PacketHeader(
                seq = ctrlSeq.incrementAndGet(),
                sessionId = activeSessionId.get(),
                timestampUs = System.nanoTime() / 1_000L
            ),
            WireProtocol.IdrRequestPayload(lastGoodSeq, reason)
        )
        sendControlToActiveOrAll(pkt)
    }

    fun sendImuPacket(packet: ByteArray, length: Int, acc: FloatArray, gyro: FloatArray, imuSeq: Long) {
        if (!running.get()) return
        when (activeTransport.get()) {
            WireProtocol.TRANSPORT_USB_NCM -> udp.getTarget(WireProtocol.TRANSPORT_USB_NCM)?.let { udp.sendTo(it, packet, length) }
            WireProtocol.TRANSPORT_USB_ADB -> adbServer.sendPacket(packet, isBestEffortImu = true)
            WireProtocol.TRANSPORT_WIFI_UDP -> udp.getTarget(WireProtocol.TRANSPORT_WIFI_UDP)?.let { udp.sendTo(it, packet, length) }
        }

        // Optional throttled JSON mirror on port 8377 for LightTrackerVO compatibility (~60 Hz)
        if (voMirrorEnabled.get() && (imuSeq % 8L == 0L)) {
            val targetIp = udp.getTarget(WireProtocol.TRANSPORT_WIFI_UDP)?.ip
                ?: udp.getTarget(WireProtocol.TRANSPORT_USB_NCM)?.ip
                ?: "127.0.0.1"
            val json = "{\"acc\":[${acc[0]},${acc[1]},${acc[2]}],\"gyro\":[${gyro[0]},${gyro[1]},${gyro[2]}]}"
            val bytes = json.toByteArray(Charsets.UTF_8)
            udp.sendToRaw(targetIp, WireProtocol.DEFAULT_VO_MIRROR_PORT, bytes, bytes.size)
        }
    }

    fun activeSessionIdValue(): Long = activeSessionId.get()

    private fun buildHelloPacket(kind: Int): ByteArray {
        val (landW, landH) = WireProtocol.canonicalLandscape(screenWidth, screenHeight)
        return WireProtocol.encodeHelloPacket(
            WireProtocol.PacketHeader(
                seq = ctrlSeq.incrementAndGet(),
                sessionId = activeSessionId.get(),
                timestampUs = System.nanoTime() / 1_000L
            ),
            WireProtocol.HelloPayload(
                screenWidth = landW,
                screenHeight = landH,
                refreshRateHz = refreshRateHz,
                transportKind = kind,
                codecMask = WireProtocol.CODEC_MASK_H264 or WireProtocol.CODEC_MASK_JPEG,
                maxBitrateKbps = 0,
                clientNonce = clientNonce
            )
        )
    }

    private fun sendHelloOverUdp(target: UdpTransport.PeerTarget) {
        udp.sendTo(target, buildHelloPacket(target.kind))
    }

    private fun sendControlToActiveOrAll(pkt: ByteArray) {
        when (activeTransport.get()) {
            WireProtocol.TRANSPORT_USB_NCM -> udp.getTarget(WireProtocol.TRANSPORT_USB_NCM)?.let { udp.sendTo(it, pkt) }
            WireProtocol.TRANSPORT_USB_ADB -> adbServer.sendPacket(pkt)
            WireProtocol.TRANSPORT_WIFI_UDP -> udp.getTarget(WireProtocol.TRANSPORT_WIFI_UDP)?.let { udp.sendTo(it, pkt) }
            else -> {
                adbServer.sendPacket(pkt)
                udp.getAllTargets().forEach { udp.sendTo(it, pkt) }
            }
        }
    }

    private fun markRx(kind: Int, nowMs: Long) {
        when (kind) {
            WireProtocol.TRANSPORT_USB_NCM -> lastRxNcmMs.set(nowMs)
            WireProtocol.TRANSPORT_USB_ADB -> lastRxAdbMs.set(nowMs)
            WireProtocol.TRANSPORT_WIFI_UDP -> lastRxWifiMs.set(nowMs)
        }
    }

    private fun recomputeActiveTransport(): Int {
        val now = System.currentTimeMillis()
        val best = when {
            (now - lastRxNcmMs.get()) <= PEER_TIMEOUT_MS -> WireProtocol.TRANSPORT_USB_NCM
            (now - lastRxAdbMs.get()) <= PEER_TIMEOUT_MS -> WireProtocol.TRANSPORT_USB_ADB
            (now - lastRxWifiMs.get()) <= PEER_TIMEOUT_MS -> WireProtocol.TRANSPORT_WIFI_UDP
            else -> WireProtocol.TRANSPORT_UNKNOWN
        }
        val prev = activeTransport.getAndSet(best)
        if (prev != best) {
            Log.i(TAG, "Transport switch: ${WireProtocol.transportName(prev)} -> ${WireProtocol.transportName(best)}")
            if (best != WireProtocol.TRANSPORT_UNKNOWN) {
                requestIdr(0L, WireProtocol.IDR_REASON_TRANSPORT_SWITCH)
            }
            emitStats()
        }
        return best
    }

    private fun handlePacket(kind: Int, hdr: WireProtocol.PacketHeader, payload: ByteArray, peerIp: String) {
        val now = System.currentTimeMillis()
        markRx(kind, now)
        if (hdr.sessionId != 0L) {
            activeSessionId.set(hdr.sessionId)
        }
        val currentActive = recomputeActiveTransport()

        when (hdr.type) {
            WireProtocol.MSG_STREAM_CONFIG -> {
                val cfg = WireProtocol.decodeStreamConfig(payload, 0, payload.size) ?: return
                lastConfig.set(cfg)
                activeCodec.set(cfg.activeCodec)
                onStreamConfig(cfg)
                emitStats()
            }
            WireProtocol.MSG_VIDEO_FRAME -> {
                if (kind == currentActive || currentActive == WireProtocol.TRANSPORT_UNKNOWN) {
                    if (hdr.subType != activeCodec.get()) {
                        activeCodec.set(hdr.subType)
                    }
                    onVideoFrame(hdr, payload)
                }
            }
            WireProtocol.MSG_HEARTBEAT -> {
                val hb = WireProtocol.decodeHeartbeat(payload, 0, payload.size) ?: return
                if (hb.echoTimestampUs > 0L) {
                    val nowUs = System.nanoTime() / 1_000L
                    val rtt = ((nowUs - hb.echoTimestampUs) / 1_000L).toInt().coerceIn(0, 999)
                    lastRttMs.set(rtt)
                }
            }
        }
    }

    private fun tick() {
        recomputeActiveTransport()
        val active = activeTransport.get()
        val now = System.currentTimeMillis()
        // Probe standby UDP targets periodically (every 2000ms) so fallback/USB-NCM stay warm without IDR spam
        udp.getAllTargets().forEach { target ->
            if (target.kind != active) {
                val tracker = if (target.kind == WireProtocol.TRANSPORT_USB_NCM) lastHelloNcmMs else lastHelloWifiMs
                if (now - tracker.get() >= 2000L) {
                    tracker.set(now)
                    sendHelloOverUdp(target)
                }
            }
        }
        // Keep active transport alive with Heartbeat
        if (active != WireProtocol.TRANSPORT_UNKNOWN) {
            val nowUs = System.nanoTime() / 1_000L
            lastHbEchoNs.set(nowUs)
            val hb = WireProtocol.encodeHeartbeatPacket(
                WireProtocol.PacketHeader(
                    seq = ctrlSeq.incrementAndGet(),
                    sessionId = activeSessionId.get(),
                    timestampUs = nowUs
                ),
                WireProtocol.HeartbeatPayload(
                    echoTimestampUs = nowUs,
                    rxFpsX100 = 0,
                    decodedFpsX100 = 0,
                    droppedFrames = 0,
                    kbps = 0
                )
            )
            sendControlToActiveOrAll(hb)
        }
        emitStats()
    }

    private fun emitStats() {
        val cfg = lastConfig.get()
        val ncmIp = udp.getTarget(WireProtocol.TRANSPORT_USB_NCM)?.ip.orEmpty()
        val wifiIp = udp.getTarget(WireProtocol.TRANSPORT_WIFI_UDP)?.ip.orEmpty()
        val adbOk = (System.currentTimeMillis() - lastRxAdbMs.get()) <= PEER_TIMEOUT_MS
        onStatusChanged(
            Stats(
                activeTransport = activeTransport.get(),
                activeCodec = activeCodec.get(),
                streamWidth = cfg?.streamWidth ?: 0,
                streamHeight = cfg?.streamHeight ?: 0,
                targetFps = cfg?.targetFps ?: 90,
                bitrateKbps = cfg?.bitrateKbps ?: 0,
                rttMs = lastRttMs.get(),
                ncmIp = ncmIp,
                wifiIp = wifiIp,
                adbConnected = adbOk
            )
        )
    }

    companion object {
        private const val TAG = "LightVR-Transport"
        private const val PEER_TIMEOUT_MS = 3200L
    }
}
