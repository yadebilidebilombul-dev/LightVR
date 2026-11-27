package com.iwantriker.lightvr_agent

import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.util.Log
import kotlinx.coroutines.*
import kotlinx.coroutines.channels.Channel
import org.json.JSONObject
import java.net.DatagramPacket
import java.net.DatagramSocket
import java.net.InetAddress
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.util.concurrent.ConcurrentHashMap
import java.util.concurrent.Executors

class NetworkManager {
    private val TAG = "NetworkManager"
    private companion object {
        const val FORCE_H264 = false // Switched back to JPEG (H264 code kept for reference)
    }
    private val serverIp = "192.168.0.2"
    private val sensorPort = 5055
    private val framePort = 4047
    private val cameraPort = 7556
    private val voImuPort = 8377  // Additional port for VO IMU data
    
    // 1. ОДИН сокет для отправки всех UDP пакетов (гораздо быстрее и надежнее)
    private var udpSendSocket: DatagramSocket? = null
    private var frameReceiveSocket: DatagramSocket? = null
    
    // 2. Предварительно кэшированные адреса и пакеты для избавления от аллокаций
    private var serverAddress: InetAddress? = null
    private var sensorPacket: DatagramPacket? = null
    private var voImuPacket: DatagramPacket? = null
    private var signalPacket: DatagramPacket? = null

    @Volatile
    private var isRunning = false

    private val sensorExecutor = Executors.newSingleThreadExecutor()
    private val tcpTransport = TcpTransportManager()
    
    @Volatile
    var activeTransport: String = "none"
        private set
    var onTransportChanged: ((String) -> Unit)? = null
    
    private val MAGIC = "VRLI".toByteArray()
    private val supportedCodecs = listOf("h264", "jpeg")
    
    @Volatile var incomingFps = 0f
    @Volatile var decodedFps = 0f
    private var incomingFrameCount = 0
    private var decodedFrameCount = 0
    private var lastFpsUpdateTime = 0L
    
    private val videoFragments = ConcurrentHashMap<Long, BinaryFragmentBuffer>()
    
    private val decodeOptions = BitmapFactory.Options().apply {
        inMutable = true
        inSampleSize = 1
        inPreferredConfig = Bitmap.Config.ARGB_8888 
    }

    private var bitmapBuffer1: Bitmap? = null
    private var bitmapBuffer2: Bitmap? = null
    private var usingBuffer1 = true

    private val assemblyBuffer = ByteArray(1024 * 1024) 
    private val decodeChannel = Channel<ByteArray>(10) 
    
    private var h264Decoder: H264Decoder? = null 
    private var outgoingFrameId = 0
    private var onFrameReceived: (() -> Unit)? = null

    private data class BinaryFragmentBuffer(
        val total: Int,
        val chunks: Array<ByteArray?>,
        var receivedCount: Int = 0,
        val timestamp: Long = System.currentTimeMillis(),
        val codec: Int = 0 
    )

    init {
        // Инициализируем сеть один раз при старте, чтобы не делать DNS-лукап в горячем цикле
        Thread {
            try {
                serverAddress = InetAddress.getByName(serverIp)
                udpSendSocket = DatagramSocket()
                
                val dummyBuffer = ByteArray(0)
                sensorPacket = DatagramPacket(dummyBuffer, 0, serverAddress, sensorPort)
                voImuPacket = DatagramPacket(dummyBuffer, 0, serverAddress, voImuPort)
                signalPacket = DatagramPacket(dummyBuffer, 0, serverAddress, framePort)
            } catch (e: Exception) {
                Log.e(TAG, "Failed to initialize network: ${e.message}")
            }
        }.start()
    }

    // =========================================================
    // SENSOR & IMU METHODS (Оптимизировано для 400Hz+)
    // =========================================================

    // Оставлено для совместимости старого кода
    fun sendSensorDataSync(json: JSONObject) {
        sendSensorStringSync(json.toString())
    }
    
    suspend fun sendSensorData(json: JSONObject) {
        sendSensorStringSync(json.toString())
    }

    // БЫСТРЫЙ метод для 6DOF (ARCore). Никаких JSONObject!
    fun sendVisualPoseSync(timestampNs: Long, x: Float, y: Float, z: Float) {
        // Прямая строковая интерполяция работает в разы быстрее и не нагружает Garbage Collector
        val payload = """{"t":${System.currentTimeMillis()},"pose_t":$timestampNs,"pose":[$x,$y,$z]}"""
        sendSensorStringSync(payload)
    }

    suspend fun sendVisualPose(timestampNs: Long, x: Float, y: Float, z: Float) {
        sendVisualPoseSync(timestampNs, x, y, z)
    }

    // НОВЫЙ БЫСТРЫЙ метод специально для стриминга сырого IMU 
    fun sendImuDataSync(timestampNs: Long, ax: Float, ay: Float, az: Float, gx: Float, gy: Float, gz: Float) {
        val payload = """{"t":${System.currentTimeMillis()},"imu_t":$timestampNs,"acc":[$ax,$ay,$az],"gyro":[$gx,$gy,$gz]}"""
        sendSensorStringSync(payload)
    }

    // Единый конвейер отправки без аллокации сокетов
    private fun sendSensorStringSync(payload: String) {
        sensorExecutor.execute {
            try {
                if (tcpTransport.currentMode == TcpTransportManager.TransportMode.USB) {
                    tcpTransport.sendSensorData(payload)
                } else {
                    val bytes = payload.toByteArray()
                    
                    // Отправка на основной порт
                    sensorPacket?.let {
                        it.setData(bytes)
                        udpSendSocket?.send(it)
                    }
                    
                    // Дублирование на порт VO IMU (8377)
                    voImuPacket?.let {
                        it.setData(bytes)
                        udpSendSocket?.send(it)
                    }
                }
            } catch (e: Exception) {
                Log.e(TAG, "Error sending sensor data: ${e.message}")
            }
        }
    }

    // =========================================================
    // SYSTEM SIGNALS
    // =========================================================

    suspend fun sendCenteringSignal() = withContext(Dispatchers.IO) {
        try {
            val bytes = """{"center":true}""".toByteArray()
            signalPacket?.let {
                it.setData(bytes)
                udpSendSocket?.send(it)
            }
        } catch (e: Exception) {
            Log.e(TAG, "Error sending centering signal: ${e.message}")
        }
    }

    private fun sendCodecCapabilities() {
        try {
            val codecJson = JSONObject().apply {
                put("codecs", org.json.JSONArray(supportedCodecs))
            }
            val bytes = codecJson.toString().toByteArray()
            signalPacket?.let {
                it.setData(bytes)
                udpSendSocket?.send(it)
            }
            Log.d(TAG, "Sent codec capabilities: $supportedCodecs")
        } catch (e: Exception) {
            Log.e(TAG, "Error sending codec capabilities: ${e.message}")
        }
    }

    // =========================================================
    // CAMERA STREAMING (Archived)
    // =========================================================

    suspend fun sendCameraFrame(jpegData: ByteArray) = withContext(Dispatchers.IO) {
        /* 
        Archived camera streaming to server as per requirements
        */
    }

    // =========================================================
    // FRAME RECEIVER
    // =========================================================

    suspend fun startFrameReceiver(decoder: H264Decoder? = null, onUpdate: (FrameUpdate) -> Unit) = coroutineScope {
        isRunning = true
        h264Decoder = decoder
        Log.d(TAG, "Starting frame receiver (USB auto-detect)")
        
        incomingFrameCount = 0
        decodedFrameCount = 0
        lastFpsUpdateTime = System.currentTimeMillis()

        launch(Dispatchers.Default) {
            while (isRunning) {
                delay(1000)
                val currentTime = System.currentTimeMillis()
                val elapsedSeconds = (currentTime - lastFpsUpdateTime) / 1000f
                if (elapsedSeconds > 0) {
                    incomingFps = incomingFrameCount / elapsedSeconds
                    decodedFps = decodedFrameCount / elapsedSeconds
                    incomingFrameCount = 0
                    decodedFrameCount = 0
                    lastFpsUpdateTime = currentTime
                }
            }
        }

        val decoderJob = launch(Dispatchers.Default) {
            for (frameData in decodeChannel) {
                if (!isRunning) break
                processFrameData(frameData, onUpdate)
            }
        }

        tcpTransport.onFrameData = { data, codec ->
            incomingFrameCount++
            val buffer = BinaryFragmentBuffer(
                total = 1,
                chunks = arrayOf(data),
                receivedCount = 1,
                codec = codec
            )
            assembleAndSendToDecoder(buffer)
        }
        tcpTransport.onFrameReceived = {
            onFrameReceived?.invoke()
        }
        tcpTransport.onModeChanged = { mode ->
            activeTransport = if (mode == TcpTransportManager.TransportMode.USB) "USB" else "WiFi"
            onTransportChanged?.invoke(activeTransport)
            Log.d(TAG, "Transport changed: $activeTransport")
        }
        tcpTransport.start(this@coroutineScope)

        delay(1500)

        if (tcpTransport.currentMode != TcpTransportManager.TransportMode.USB) {
            Log.d(TAG, "USB not available, starting WiFi (UDP) fallback")
            activeTransport = "WiFi"
            onTransportChanged?.invoke(activeTransport)

            withContext(Dispatchers.IO) {
                try {
                    frameReceiveSocket = DatagramSocket(framePort).apply {
                        receiveBufferSize = 2 * 1024 * 1024
                    }
                    sendCodecCapabilities()

                    val buffer = ByteArray(65535)
                    while (isRunning) {
                        val packet = DatagramPacket(buffer, buffer.size)
                        try {
                            frameReceiveSocket?.receive(packet)
                        } catch (e: Exception) {
                            if (isRunning) Log.e(TAG, "Receive error: ${e.message}")
                            continue
                        }

                        if (isBinaryPacket(packet)) {
                            handleBinaryPacket(packet)
                        }
                    }
                } catch (e: Exception) {
                    Log.e(TAG, "Frame receiver error: ${e.message}")
                } finally {
                    stop()
                    decoderJob.cancel()
                }
            }
        } else {
            Log.d(TAG, "USB transport active, skipping WiFi")
        }
    }

    private fun isBinaryPacket(packet: DatagramPacket): Boolean {
        if (packet.length < 5) return false
        return packet.data[0] == MAGIC[0] && packet.data[1] == MAGIC[1] && 
               packet.data[2] == MAGIC[2] && packet.data[3] == MAGIC[3]
    }

    private fun handleBinaryPacket(packet: DatagramPacket) {
        val bb = ByteBuffer.wrap(packet.data, 0, packet.length).order(ByteOrder.BIG_ENDIAN)
        bb.position(4)

        val type = bb.get().toInt()
        if (type != 1) return

        val codec = bb.get().toInt()
        val frameId = bb.getInt()
        val eye = bb.get().toInt()
        val total = bb.getShort().toInt()
        val index = bb.getShort().toInt()

        if (total <= 0 || index >= total) return

        val dataSize = packet.length - bb.position()
        val data = ByteArray(dataSize)
        bb.get(data)

        val key = (frameId.toLong() shl 16) or (eye.toLong() shl 8) or codec.toLong()
        val buffer = videoFragments.getOrPut(key) {
            BinaryFragmentBuffer(total, arrayOfNulls<ByteArray>(total), codec = codec)
        }

        if (buffer.chunks[index] == null) {
            buffer.chunks[index] = data
            buffer.receivedCount++
        }

        if (buffer.receivedCount == total) {
            videoFragments.remove(key)
            assembleAndSendToDecoder(buffer)
        }

        if (frameId % 200 == 0) cleanOldBuffers()
    }

    private fun assembleAndSendToDecoder(buffer: BinaryFragmentBuffer) {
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
            
            val decoder = h264Decoder
            if ((FORCE_H264 || buffer.codec == 1) && decoder != null && decoder.isRunning()) {
                if (decoder.decodeFrame(frameData)) {
                    decodedFrameCount++
                }
            } else {
                decodeChannel.trySend(frameData)
            }
        }
    }

    private fun processFrameData(data: ByteArray, onUpdate: (FrameUpdate) -> Unit) {
        try {
            val targetBitmap = if (usingBuffer1) bitmapBuffer1 else bitmapBuffer2
            decodeOptions.inBitmap = targetBitmap
            
            val decoded = try {
                BitmapFactory.decodeByteArray(data, 0, data.size, decodeOptions)
            } catch (e: Exception) {
                decodeOptions.inBitmap = null
                val newBitmap = BitmapFactory.decodeByteArray(data, 0, data.size, decodeOptions)
                if (usingBuffer1) bitmapBuffer1 = newBitmap else bitmapBuffer2 = newBitmap
                newBitmap
            }

            if (decoded != null) {
                decodedFrameCount++
                onUpdate(FrameUpdate(frame = decoded, isH264 = false))
                usingBuffer1 = !usingBuffer1
            }
        } catch (e: Exception) {
            Log.e(TAG, "Decoding error: ${e.message}")
        }
    }

    private fun cleanOldBuffers() {
        val now = System.currentTimeMillis()
        videoFragments.entries.removeIf { now - it.value.timestamp > 1000 }
    }

    data class FrameUpdate(val frame: Bitmap?, val isH264: Boolean = false)
    
    fun setOnFrameReceived(callback: () -> Unit) {
        onFrameReceived = callback
    }

    fun stop() {
        isRunning = false
        tcpTransport.stop()
        frameReceiveSocket?.close()
        udpSendSocket?.close()
        decodeChannel.close()
        videoFragments.clear()
        // sensorExecutor.shutdown() // Лучше не убивать экзекутор здесь, если планируется переподключение
    }
}