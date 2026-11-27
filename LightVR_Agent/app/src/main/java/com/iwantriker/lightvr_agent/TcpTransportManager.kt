package com.iwantriker.lightvr_agent

import android.util.Log
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.launch
import java.io.BufferedInputStream
import java.io.BufferedOutputStream
import java.net.InetSocketAddress
import java.net.Socket
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.util.concurrent.ConcurrentHashMap
import java.util.concurrent.LinkedBlockingQueue

class TcpTransportManager {

    companion object {
        private const val TAG = "TcpTransport"
        private const val FRAME_PORT = 4048
        private const val SENSOR_PORT = 4049
        private const val CONNECT_TIMEOUT_MS = 3000
        private const val RECONNECT_DELAY_MS = 2000L
        private val MAGIC_VRLI = byteArrayOf(0x56, 0x52, 0x4C, 0x49) // "VRLI"
    }

    enum class TransportMode { USB, WIFI, NONE }

    @Volatile
    var currentMode: TransportMode = TransportMode.NONE
        private set

    var onModeChanged: ((TransportMode) -> Unit)? = null

    private var frameSocket: Socket? = null
    private var sensorSocket: Socket? = null
    private var frameInput: BufferedInputStream? = null
    private var frameOutput: BufferedOutputStream? = null
    private var sensorInput: BufferedInputStream? = null
    private var sensorOutput: BufferedOutputStream? = null

    @Volatile
    private var isRunning = false
    private var receiverJob: Job? = null
    private var sensorSendJob: Job? = null

    private data class FragmentBuffer(
        val total: Int,
        val chunks: Array<ByteArray?>,
        var receivedCount: Int = 0,
        val codec: Int = 0,
        val timestamp: Long = System.currentTimeMillis()
    )
    private val videoFragments = ConcurrentHashMap<Long, FragmentBuffer>()

    var onFrameReceived: (() -> Unit)? = null
    var onFrameData: ((ByteArray, Int) -> Unit)? = null

    // Use a larger queue for sensor data to prevent blocking at high rates
    private val sensorDataQueue = LinkedBlockingQueue<String>(100)

    private val supportedCodecs = listOf("h264", "jpeg")

    private val assemblyBuffer = ByteArray(2 * 1024 * 1024)

    fun start(scope: CoroutineScope) {
        if (isRunning) return
        isRunning = true
        currentMode = TransportMode.USB

        receiverJob = scope.launch(Dispatchers.IO) {
            connectAndReceiveFrames()
        }

        sensorSendJob = scope.launch(Dispatchers.IO) {
            connectAndSendSensors()
        }

        Log.d(TAG, "TCP transport started")
    }

    fun stop() {
        isRunning = false
        currentMode = TransportMode.NONE
        receiverJob?.cancel()
        sensorSendJob?.cancel()

        try { frameSocket?.close() } catch (_: Exception) {}
        try { sensorSocket?.close() } catch (_: Exception) {}
        frameSocket = null
        sensorSocket = null
        frameInput = null
        frameOutput = null
        sensorInput = null
        sensorOutput = null
        videoFragments.clear()
        Log.d(TAG, "TCP transport stopped")
    }

    private fun connectAndReceiveFrames() {
        while (isRunning) {
            try {
                Log.d(TAG, "Connecting to PC frame channel on $FRAME_PORT...")
                val sock = Socket()
                sock.connect(InetSocketAddress("127.0.0.1", FRAME_PORT), CONNECT_TIMEOUT_MS)
                sock.soTimeout = 0
                frameSocket = sock
                frameInput = BufferedInputStream(sock.getInputStream())
                frameOutput = BufferedOutputStream(sock.getOutputStream())

                currentMode = TransportMode.USB
                onModeChanged?.invoke(currentMode)
                Log.d(TAG, "Connected to PC frame channel")

                sendCodecCapabilities()

                while (isRunning) {
                    val input = frameInput ?: break
                    val payload = readTcpMessage(input) ?: break
                    handleFramePayload(payload)
                }
            } catch (e: Exception) {
                if (isRunning) {
                    Log.w(TAG, "Frame connection lost: ${e.message}")
                    currentMode = TransportMode.NONE
                    onModeChanged?.invoke(currentMode)
                }
            } finally {
                try { frameSocket?.close() } catch (_: Exception) {}
                frameSocket = null
                frameInput = null
                frameOutput = null
            }

            if (isRunning) {
                Log.d(TAG, "Reconnecting in ${RECONNECT_DELAY_MS}ms...")
                Thread.sleep(RECONNECT_DELAY_MS)
            }
        }
    }

    private fun handleFramePayload(payload: ByteArray) {
        if (payload.size < 5) return
        if (payload[0] != MAGIC_VRLI[0] || payload[1] != MAGIC_VRLI[1] ||
            payload[2] != MAGIC_VRLI[2] || payload[3] != MAGIC_VRLI[3]) return

        val bb = ByteBuffer.wrap(payload).order(ByteOrder.BIG_ENDIAN)
        bb.position(4)
        val type = bb.get().toInt()
        if (type != 1) return

        val codec = bb.get().toInt()
        val frameId = bb.int
        val eye = bb.get().toInt()
        val total = bb.short.toInt()
        val index = bb.short.toInt()

        if (total <= 0 || index >= total) return

        val dataSize = payload.size - bb.position()
        val data = ByteArray(dataSize)
        bb.get(data)

        // Use same key format as UDP: (frameId << 16) | (eye << 8) | codec
        val key = (frameId.toLong() shl 16) or (eye.toLong() shl 8) or codec.toLong()
        val buffer = videoFragments.getOrPut(key) {
            FragmentBuffer(total, arrayOfNulls(total), codec = codec)
        }

        if (buffer.chunks[index] == null) {
            buffer.chunks[index] = data
            buffer.receivedCount++
        }

        if (buffer.receivedCount == total) {
            videoFragments.remove(key)
            assembleFrame(buffer)
        }

        // Clean old buffers periodically
        if (frameId % 200 == 0) cleanOldBuffers()
    }

    private fun cleanOldBuffers() {
        val now = System.currentTimeMillis()
        videoFragments.entries.removeIf { now - it.value.timestamp > 2000 } // Increased from 1000ms to 2000ms
    }

    private fun assembleFrame(buffer: FragmentBuffer) {
        synchronized(assemblyBuffer) {
            var offset = 0
            for (chunk in buffer.chunks) {
                if (chunk == null) return
                if (offset + chunk.size > assemblyBuffer.size) break
                System.arraycopy(chunk, 0, assemblyBuffer, offset, chunk.size)
                offset += chunk.size
            }
            val frameData = assemblyBuffer.copyOf(offset)
            onFrameReceived?.invoke()
            onFrameData?.invoke(frameData, buffer.codec)
        }
    }

    private fun connectAndSendSensors() {
        while (isRunning) {
            try {
                Log.d(TAG, "Connecting to PC sensor channel on $SENSOR_PORT...")
                val sock = Socket()
                sock.connect(InetSocketAddress("127.0.0.1", SENSOR_PORT), CONNECT_TIMEOUT_MS)
                sock.soTimeout = 0
                sensorSocket = sock
                sensorInput = BufferedInputStream(sock.getInputStream())
                sensorOutput = BufferedOutputStream(sock.getOutputStream())

                Log.d(TAG, "Connected to PC sensor channel")

                while (isRunning) {
                    val json = sensorDataQueue.take()
                    if (!sendTcpMessage(sensorOutput, json.toByteArray())) break
                }
            } catch (e: Exception) {
                if (isRunning) {
                    Log.w(TAG, "Sensor connection lost: ${e.message}")
                }
            } finally {
                try { sensorSocket?.close() } catch (_: Exception) {}
                sensorSocket = null
                sensorInput = null
                sensorOutput = null
            }

            if (isRunning) {
                Thread.sleep(RECONNECT_DELAY_MS)
            }
        }
    }

    fun sendSensorData(json: String) {
        if (!isRunning) return
        // Use offer with immediate false return to avoid blocking if queue is full
        // This prioritizes most recent sensor data over old data
        if (!sensorDataQueue.offer(json)) {
            // Queue is full, clear old data and add new
            sensorDataQueue.clear()
            sensorDataQueue.offer(json)
        }
    }

    fun sendVisualPose(timestampNs: Long, x: Float, y: Float, z: Float) {
        val json = org.json.JSONObject().apply {
            put("t", System.currentTimeMillis())
            put("pose_t", timestampNs)
            put("pose", org.json.JSONArray().apply {
                put(x.toDouble())
                put(y.toDouble())
                put(z.toDouble())
            })
        }.toString()
        sendSensorData(json)
    }

    private fun sendTcpMessage(out: BufferedOutputStream?, data: ByteArray): Boolean {
        if (out == null) return false
        try {
            val header = ByteArray(4)
            header[0] = ((data.size shr 24) and 0xFF).toByte()
            header[1] = ((data.size shr 16) and 0xFF).toByte()
            header[2] = ((data.size shr 8) and 0xFF).toByte()
            header[3] = (data.size and 0xFF).toByte()

            out.write(header)
            out.write(data)
            out.flush()
            return true
        } catch (e: Exception) {
            Log.e(TAG, "TCP send error: ${e.message}")
            return false
        }
    }

    private fun readTcpMessage(input: BufferedInputStream): ByteArray? {
        try {
            val header = ByteArray(4)
            var totalRead = 0
            while (totalRead < 4) {
                val n = input.read(header, totalRead, 4 - totalRead)
                if (n < 0) return null
                totalRead += n
            }

            val len = ((header[0].toInt() and 0xFF) shl 24) or
                      ((header[1].toInt() and 0xFF) shl 16) or
                      ((header[2].toInt() and 0xFF) shl 8) or
                      (header[3].toInt() and 0xFF)

            if (len <= 0 || len > 16 * 1024 * 1024) return null

            val payload = ByteArray(len)
            totalRead = 0
            while (totalRead < len) {
                val n = input.read(payload, totalRead, len - totalRead)
                if (n < 0) return null
                totalRead += n
            }
            return payload
        } catch (e: Exception) {
            if (isRunning) Log.e(TAG, "TCP recv error: ${e.message}")
            return null
        }
    }

    private fun sendCodecCapabilities() {
        try {
            val codecJson = org.json.JSONObject().apply {
                put("codecs", org.json.JSONArray(supportedCodecs))
            }
            val message = codecJson.toString().toByteArray()
            sendTcpMessage(frameOutput, message)
            Log.d(TAG, "Sent codec capabilities: $supportedCodecs")
        } catch (e: Exception) {
            Log.e(TAG, "Error sending codec capabilities: ${e.message}")
        }
    }
}
