package com.iwantriker.lightvr_agent.transport

import android.content.Context
import android.net.wifi.WifiManager
import android.util.Log
import com.iwantriker.lightvr_agent.protocol.UdpReassembler
import com.iwantriker.lightvr_agent.protocol.WireProtocol
import java.net.DatagramPacket
import java.net.DatagramSocket
import java.net.Inet4Address
import java.net.InetAddress
import java.net.InetSocketAddress
import java.net.NetworkInterface
import java.net.SocketTimeoutException
import java.util.concurrent.atomic.AtomicBoolean

class UdpTransport(
    private val context: Context,
    private val discoveryPort: Int = WireProtocol.DEFAULT_DISCOVERY_PORT,
    private val onPacket: (kind: Int, hdr: WireProtocol.PacketHeader, payload: ByteArray, peerIp: String) -> Unit,
    private val onPacketLossDetected: (kind: Int, lastGoodSeq: Long, reason: Int) -> Unit,
    private val onDiscoveredPc: (kind: Int, pcIp: String, pcUdpPort: Int) -> Unit
) {
    data class PeerTarget(
        val ip: String,
        val port: Int,
        val kind: Int,
        val discoveredMs: Long
    )

    private val running = AtomicBoolean(false)
    private var multicastLock: WifiManager.MulticastLock? = null

    private var dataSocket: DatagramSocket? = null
    private var beaconSocket: DatagramSocket? = null
    private var dataRxThread: Thread? = null
    private var beaconRxThread: Thread? = null

    private val reassembler = UdpReassembler()
    private val peerLock = Object()
    private var ncmTarget: PeerTarget? = null
    private var wifiTarget: PeerTarget? = null
    private var manualTargetIp: String? = null

    fun setManualPcIp(ip: String?) {
        synchronized(peerLock) {
            manualTargetIp = ip?.trim()?.takeIf { it.isNotEmpty() }
            if (manualTargetIp != null) {
                val addr = runCatching { InetAddress.getByName(manualTargetIp) }.getOrNull()
                val kind = if (addr != null) classifyInterfaceKind(addr) else WireProtocol.TRANSPORT_WIFI_UDP
                val target = PeerTarget(manualTargetIp!!, WireProtocol.DEFAULT_UDP_PORT, kind, System.currentTimeMillis())
                if (kind == WireProtocol.TRANSPORT_USB_NCM) ncmTarget = target else wifiTarget = target
            }
        }
    }

    fun getTarget(kind: Int): PeerTarget? = synchronized(peerLock) {
        when (kind) {
            WireProtocol.TRANSPORT_USB_NCM -> ncmTarget
            WireProtocol.TRANSPORT_WIFI_UDP -> wifiTarget
            else -> null
        }
    }

    fun getAllTargets(): List<PeerTarget> = synchronized(peerLock) {
        listOfNotNull(ncmTarget, wifiTarget)
    }

    fun start() {
        if (!running.compareAndSet(false, true)) return

        try {
            val wm = context.applicationContext.getSystemService(Context.WIFI_SERVICE) as? WifiManager
            multicastLock = wm?.createMulticastLock("LightVR-Discovery")?.apply {
                setReferenceCounted(false)
                acquire()
            }
        } catch (t: Throwable) {
            Log.w(TAG, "MulticastLock acquire failed: ${t.message}")
        }

        reassembler.reset()
        dataSocket = DatagramSocket().apply {
            receiveBufferSize = 2 * 1024 * 1024
            sendBufferSize = 256 * 1024
            soTimeout = 150
        }
        beaconSocket = DatagramSocket(null).apply {
            reuseAddress = true
            broadcast = true
            soTimeout = 400
            bind(InetSocketAddress(discoveryPort))
        }

        dataRxThread = Thread({ dataRxLoop() }, "LightVR-UdpDataRx").apply {
            priority = Thread.MAX_PRIORITY
            start()
        }
        beaconRxThread = Thread({ beaconRxLoop() }, "LightVR-UdpBeaconRx").apply {
            start()
        }
    }

    fun stop() {
        if (!running.compareAndSet(true, false)) return
        try {
            dataSocket?.close()
        } catch (_: Throwable) {
        }
        try {
            beaconSocket?.close()
        } catch (_: Throwable) {
        }
        dataRxThread?.join(400)
        beaconRxThread?.join(400)
        dataSocket = null
        beaconSocket = null
        dataRxThread = null
        beaconRxThread = null

        try {
            multicastLock?.takeIf { it.isHeld }?.release()
        } catch (_: Throwable) {
        }
        multicastLock = null
    }

    fun sendTo(target: PeerTarget, packet: ByteArray, length: Int = packet.size): Boolean {
        val sock = dataSocket ?: return false
        if (sock.isClosed) return false
        return try {
            val addr = InetAddress.getByName(target.ip)
            sock.send(DatagramPacket(packet, length, addr, target.port))
            true
        } catch (_: Throwable) {
            false
        }
    }

    fun sendToRaw(ip: String, port: Int, data: ByteArray, length: Int = data.size) {
        val sock = dataSocket ?: return
        if (sock.isClosed) return
        try {
            val addr = InetAddress.getByName(ip)
            sock.send(DatagramPacket(data, length, addr, port))
        } catch (_: Throwable) {
        }
    }

    private fun dataRxLoop() {
        val buf = ByteArray(2048)
        val pkt = DatagramPacket(buf, buf.size)
        var lastKnownSeq = 0L
        var lastKnownKind = WireProtocol.TRANSPORT_WIFI_UDP

        while (running.get()) {
            val sock = dataSocket ?: break
            try {
                pkt.length = buf.size
                sock.receive(pkt)
                val peerIp = pkt.address?.hostAddress ?: continue
                val kind = synchronized(peerLock) {
                    if (ncmTarget?.ip == peerIp) WireProtocol.TRANSPORT_USB_NCM
                    else if (wifiTarget?.ip == peerIp) WireProtocol.TRANSPORT_WIFI_UDP
                    else classifyInterfaceKind(pkt.address)
                }
                lastKnownKind = kind

                val nowMs = System.currentTimeMillis()
                val res = reassembler.pushDatagram(buf, pkt.length, nowMs)
                if (res.sessionReset) {
                    onPacketLossDetected(kind, 0L, WireProtocol.IDR_REASON_TRANSPORT_SWITCH)
                }
                if (res.droppedWithoutCompletion) {
                    onPacketLossDetected(kind, lastKnownSeq, WireProtocol.IDR_REASON_PACKET_LOSS)
                }
                val reassembled = res.packet
                if (reassembled != null) {
                    if (reassembled.header.type == WireProtocol.MSG_VIDEO_FRAME) {
                        lastKnownSeq = reassembled.header.seq
                    }
                    onPacket(kind, reassembled.header, reassembled.payload, peerIp)
                }
            } catch (_: SocketTimeoutException) {
                val expired = reassembler.expireStale(System.currentTimeMillis(), 45L)
                if (expired != null) {
                    onPacketLossDetected(lastKnownKind, lastKnownSeq, WireProtocol.IDR_REASON_PACKET_LOSS)
                }
            } catch (t: Throwable) {
                if (running.get()) {
                    Log.w(TAG, "UDP Rx error: ${t.message}")
                }
            }
        }
    }

    private fun beaconRxLoop() {
        val buf = ByteArray(512)
        val pkt = DatagramPacket(buf, buf.size)
        while (running.get()) {
            val sock = beaconSocket ?: break
            try {
                pkt.length = buf.size
                sock.receive(pkt)
                val hdr = WireProtocol.decodeHeader(buf, pkt.length, 0) ?: continue
                if (hdr.type != WireProtocol.MSG_DISCOVERY_BEACON) continue
                val payloadLen = pkt.length - WireProtocol.HEADER_SIZE
                val beacon = WireProtocol.decodeDiscoveryBeacon(buf, WireProtocol.HEADER_SIZE, payloadLen) ?: continue

                val senderAddr = pkt.address ?: continue
                val ip = senderAddr.hostAddress ?: continue
                val kind = classifyInterfaceKind(senderAddr)
                val port = if (beacon.pcUdpPort in 1024..65535) beacon.pcUdpPort else WireProtocol.DEFAULT_UDP_PORT

                val nowMs = System.currentTimeMillis()
                var changed = false
                synchronized(peerLock) {
                    val target = PeerTarget(ip, port, kind, nowMs)
                    if (kind == WireProtocol.TRANSPORT_USB_NCM) {
                        changed = (ncmTarget?.ip != ip || ncmTarget?.port != port)
                        ncmTarget = target
                    } else {
                        changed = (wifiTarget?.ip != ip || wifiTarget?.port != port)
                        wifiTarget = target
                    }
                }
                if (changed) {
                    Log.i(TAG, "Discovered PC beacon ($ip:$port) on ${WireProtocol.transportName(kind)}")
                }
                onDiscoveredPc(kind, ip, port)
            } catch (_: SocketTimeoutException) {
            } catch (t: Throwable) {
                if (running.get()) {
                    Log.w(TAG, "Beacon Rx error: ${t.message}")
                }
            }
        }
    }

    private fun classifyInterfaceKind(remoteAddr: InetAddress): Int {
        if (remoteAddr !is Inet4Address) return WireProtocol.TRANSPORT_WIFI_UDP
        val remoteBytes = remoteAddr.address
        try {
            val interfaces = NetworkInterface.getNetworkInterfaces() ?: return WireProtocol.TRANSPORT_WIFI_UDP
            for (iface in interfaces) {
                if (!iface.isUp || iface.isLoopback) continue
                val ifName = iface.name.lowercase()
                for (ia in iface.interfaceAddresses) {
                    val localAddr = ia.address
                    if (localAddr !is Inet4Address) continue
                    val prefix = ia.networkPrefixLength.toInt().coerceIn(0, 32)
                    if (sameSubnet(localAddr.address, remoteBytes, prefix)) {
                        return if (ifName.contains("ncm") || ifName.contains("rndis") ||
                            ifName.contains("usb") || ifName.startsWith("eth")
                        ) {
                            WireProtocol.TRANSPORT_USB_NCM
                        } else {
                            WireProtocol.TRANSPORT_WIFI_UDP
                        }
                    }
                }
            }
        } catch (_: Throwable) {
        }
        return WireProtocol.TRANSPORT_WIFI_UDP
    }

    private fun sameSubnet(a: ByteArray, b: ByteArray, prefixLen: Int): Boolean {
        if (a.size != 4 || b.size != 4 || prefixLen <= 0) return false
        val mask = (-1 shl (32 - prefixLen))
        val ia = ((a[0].toInt() and 0xFF) shl 24) or ((a[1].toInt() and 0xFF) shl 16) or
            ((a[2].toInt() and 0xFF) shl 8) or (a[3].toInt() and 0xFF)
        val ib = ((b[0].toInt() and 0xFF) shl 24) or ((b[1].toInt() and 0xFF) shl 16) or
            ((b[2].toInt() and 0xFF) shl 8) or (b[3].toInt() and 0xFF)
        return (ia and mask) == (ib and mask)
    }

    companion object {
        private const val TAG = "LightVR-Udp"
    }
}
