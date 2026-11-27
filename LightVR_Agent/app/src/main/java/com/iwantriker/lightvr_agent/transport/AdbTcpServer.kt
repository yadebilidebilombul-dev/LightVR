package com.iwantriker.lightvr_agent.transport

import android.util.Log
import com.iwantriker.lightvr_agent.protocol.WireProtocol
import java.io.BufferedInputStream
import java.io.DataInputStream
import java.io.IOException
import java.io.OutputStream
import java.net.InetAddress
import java.net.ServerSocket
import java.net.Socket
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.util.concurrent.ArrayBlockingQueue
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicReference

// Listens on 127.0.0.1:4048 for PC `adb forward tcp:4048 tcp:4048` connections.
class AdbTcpServer(
    private val port: Int = WireProtocol.DEFAULT_ADB_TCP_PORT,
    private val helloProvider: () -> ByteArray,
    private val onPacket: (WireProtocol.PacketHeader, ByteArray) -> Unit,
    private val onConnectionState: (connected: Boolean) -> Unit
) {
    private val running = AtomicBoolean(false)
    private val serverRef = AtomicReference<ServerSocket?>(null)
    private val clientRef = AtomicReference<Socket?>(null)
    private val writeQueue = ArrayBlockingQueue<ByteArray>(32)

    private var acceptThread: Thread? = null
    private var writerThread: Thread? = null

    fun start() {
        if (!running.compareAndSet(false, true)) return
        acceptThread = Thread({ acceptLoop() }, "LightVR-AdbAccept").apply { start() }
    }

    fun stop() {
        if (!running.compareAndSet(true, false)) return
        closeClient()
        try {
            serverRef.getAndSet(null)?.close()
        } catch (_: Throwable) {
        }
        acceptThread?.join(500)
        acceptThread = null
        writerThread?.join(500)
        writerThread = null
    }

    fun sendPacket(packetWithoutPrefix: ByteArray, isBestEffortImu: Boolean = false): Boolean {
        if (clientRef.get()?.isConnected != true) return false
        val framed = WireProtocol.wrapTcpFrame(packetWithoutPrefix)
        if (isBestEffortImu) {
            // Never block sensor thread; keep queue uncongested for StreamConfig/IDR/Heartbeat.
            return if (writeQueue.remainingCapacity() > 8) writeQueue.offer(framed) else false
        }
        if (!writeQueue.offer(framed)) {
            writeQueue.poll()
            return writeQueue.offer(framed)
        }
        return true
    }

    private fun acceptLoop() {
        while (running.get()) {
            var srv: ServerSocket? = null
            try {
                srv = ServerSocket().apply {
                    reuseAddress = true
                    bind(java.net.InetSocketAddress(InetAddress.getLoopbackAddress(), port), 4)
                    soTimeout = 1000
                }
                serverRef.set(srv)
                Log.i(TAG, "Listening on 127.0.0.1:$port for adb forward")

                while (running.get()) {
                    val sock = try {
                        srv.accept()
                    } catch (_: java.net.SocketTimeoutException) {
                        continue
                    }
                    handleClientSession(sock)
                }
            } catch (t: Throwable) {
                if (running.get()) {
                    Log.w(TAG, "ServerSocket error: ${t.message}")
                    try {
                        Thread.sleep(500)
                    } catch (_: InterruptedException) {
                        break
                    }
                }
            } finally {
                try {
                    srv?.close()
                } catch (_: Throwable) {
                }
            }
        }
    }

    private fun handleClientSession(sock: Socket) {
        closeClient()
        try {
            sock.tcpNoDelay = true
            sock.receiveBufferSize = 512 * 1024
            sock.sendBufferSize = 256 * 1024
            sock.soTimeout = 4000
            clientRef.set(sock)
            writeQueue.clear()
            onConnectionState(true)

            val outStream = sock.getOutputStream()
            val sessionActive = AtomicBoolean(true)

            writerThread = Thread({ writeLoop(sock, outStream, sessionActive) }, "LightVR-AdbWrite").apply {
                start()
            }

            // Immediately initiate HELLO after PC accepts adb-forwarded connection.
            sendPacket(helloProvider())

            val dis = DataInputStream(BufferedInputStream(sock.getInputStream(), 65536))
            val lenBuf = ByteArray(4)
            while (running.get() && sessionActive.get()) {
                dis.readFully(lenBuf)
                val bodyLen = ByteBuffer.wrap(lenBuf).order(ByteOrder.LITTLE_ENDIAN).int
                if (bodyLen < WireProtocol.HEADER_SIZE || bodyLen > WireProtocol.MAX_FRAME_BYTES + WireProtocol.HEADER_SIZE) {
                    throw IOException("Invalid TCP frame length: $bodyLen")
                }
                val body = ByteArray(bodyLen)
                dis.readFully(body)
                val hdr = WireProtocol.decodeHeader(body, WireProtocol.HEADER_SIZE, 0) ?: continue
                val payloadLen = bodyLen - WireProtocol.HEADER_SIZE
                val payload = ByteArray(payloadLen)
                if (payloadLen > 0) {
                    System.arraycopy(body, WireProtocol.HEADER_SIZE, payload, 0, payloadLen)
                }
                onPacket(hdr, payload)
            }
        } catch (e: Throwable) {
            if (running.get()) {
                Log.i(TAG, "ADB TCP session closed: ${e.message}")
            }
        } finally {
            closeClient()
            writerThread?.interrupt()
            writerThread?.join(300)
            writerThread = null
            onConnectionState(false)
        }
    }

    private fun writeLoop(sock: Socket, out: OutputStream, active: AtomicBoolean) {
        try {
            while (running.get() && active.get() && !sock.isClosed) {
                val frame = writeQueue.take()
                out.write(frame)
                // Flush cleanly when batch drains
                if (writeQueue.isEmpty()) {
                    out.flush()
                }
            }
        } catch (_: InterruptedException) {
        } catch (t: Throwable) {
            Log.d(TAG, "ADB write error: ${t.message}")
        } finally {
            active.set(false)
            try {
                sock.close()
            } catch (_: Throwable) {
            }
        }
    }

    private fun closeClient() {
        val old = clientRef.getAndSet(null)
        writeQueue.clear()
        if (old != null) {
            try {
                old.close()
            } catch (_: Throwable) {
            }
        }
    }

    companion object {
        private const val TAG = "LightVR-AdbTcp"
    }
}
