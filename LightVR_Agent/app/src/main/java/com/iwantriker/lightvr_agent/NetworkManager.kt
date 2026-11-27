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
    
    private var sensorSocket: DatagramSocket? = null
    private var frameSocket: DatagramSocket? = null
    private var cameraSocket: DatagramSocket? = null
    private var voImuSocket: DatagramSocket? = null
    private val sensorSendLock = Any()
    @Volatile
    private var isRunning = false

    // Single-threaded executor for sensor data to avoid race conditions
    private val sensorExecutor = Executors.newSingleThreadExecutor()

    // USB/TCP transport
    private val tcpTransport = TcpTransportManager()
    @Volatile
    var activeTransport: String = "none"
        private set
    var onTransportChanged: ((String) -> Unit)? = null
    
    private val MAGIC = "VRLI".toByteArray()
    
    // Codec capabilities
    private val supportedCodecs = listOf("h264", "jpeg") // Android supports both
    @Volatile
    private var codecNegotiated = false
    
    // FPS counters
    @Volatile
    var incomingFps = 0f
    @Volatile
    var decodedFps = 0f
    private var incomingFrameCount = 0
    private var decodedFrameCount = 0
    private var lastFpsUpdateTime = 0L
    
    // Fragment reassembly: Map<primitive key, FragmentBuffer>
    private val videoFragments = ConcurrentHashMap<Long, BinaryFragmentBuffer>()
    
    // Reusable options for decoder
    private val decodeOptions = BitmapFactory.Options().apply {
        inMutable = true
        inSampleSize = 1
        inPreferredConfig = Bitmap.Config.ARGB_8888 // Changed from RGB_565 for better quality
    }

    // Double buffering for bitmaps to avoid race conditions during draw
    private var bitmapBuffer1: Bitmap? = null
    private var bitmapBuffer2: Bitmap? = null
    private var usingBuffer1 = true

    private val assemblyBuffer = ByteArray(1024 * 1024) // 1MB reusable buffer for frame assembly

    // Channel for passing assembled frame data to the decoder worker
    // Use buffered channel with capacity 20 to avoid dropping frames at 90+ FPS
    private val decodeChannel = Channel<ByteArray>(20) 
    
    // H.264 decoder reference
    private var h264Decoder: H264Decoder? = null 
    
    private var outgoingFrameId = 0

    private data class BinaryFragmentBuffer(
        val total: Int,
        val chunks: Array<ByteArray?>,
        var receivedCount: Int = 0,
        val timestamp: Long = System.currentTimeMillis(),
        val codec: Int = 0 // 0 = JPEG, 1 = H.264
    )

    suspend fun sendSensorData(json: JSONObject) = withContext(Dispatchers.IO) {
        try {
            if (tcpTransport.currentMode == TcpTransportManager.TransportMode.USB) {
                tcpTransport.sendSensorData(json.toString())
            } else {
                sendSensorJson(json)
            }
        } catch (e: Exception) {
            Log.e(TAG, "Error sending sensor data: ${e.message}")
        }
    }

    // Non-suspend version for direct calls from sensor callbacks
    fun sendSensorDataSync(json: JSONObject) {
        sensorExecutor.execute {
            try {
                if (tcpTransport.currentMode == TcpTransportManager.TransportMode.USB) {
                    tcpTransport.sendSensorData(json.toString())
                } else {
                    sendSensorJson(json)
                }
            } catch (e: Exception) {
                Log.e(TAG, "Error sending sensor data: ${e.message}")
            }
        }
    }

    suspend fun sendVisualPose(timestampNs: Long, x: Float, y: Float, z: Float) = withContext(Dispatchers.IO) {
        try {
            val json = JSONObject().apply {
                put("t", System.currentTimeMillis())
                put("pose_t", timestampNs)
                put("pose", org.json.JSONArray().apply {
                    put(x.toDouble())
                    put(y.toDouble())
                    put(z.toDouble())
                })
            }
            if (tcpTransport.currentMode == TcpTransportManager.TransportMode.USB) {
                tcpTransport.sendSensorData(json.toString())
            } else {
                sendSensorJson(json)
            }
        } catch (e: Exception) {
            Log.e(TAG, "Error sending visual pose: ${e.message}")
        }
    }

    private fun sendSensorJson(json: JSONObject) {
        synchronized(sensorSendLock) {
            if (sensorSocket == null) sensorSocket = DatagramSocket()
            val message = json.toString().toByteArray()
            val address = InetAddress.getByName(serverIp)
            val packet = DatagramPacket(message, message.size, address, sensorPort)
            sensorSocket?.send(packet)
        }
        
        // Duplicate send to VO IMU port (8377) for Visual Odometry
        try {
            if (voImuSocket == null) voImuSocket = DatagramSocket()
            val message = json.toString().toByteArray()
            val address = InetAddress.getByName(serverIp)
            val packet = DatagramPacket(message, message.size, address, voImuPort)
            voImuSocket?.send(packet)
        } catch (e: Exception) {
            Log.e(TAG, "Error sending VO IMU data: ${e.message}")
        }
    }
    
    private fun sendCodecCapabilities() {
        try {
            if (frameSocket == null) frameSocket = DatagramSocket()
            val codecJson = JSONObject().apply {
                put("codecs", org.json.JSONArray(supportedCodecs))
            }
            val message = codecJson.toString().toByteArray()
            val address = InetAddress.getByName(serverIp)
            val packet = DatagramPacket(message, message.size, address, framePort)
            frameSocket?.send(packet)
            Log.d(TAG, "Sent codec capabilities: $supportedCodecs")
        } catch (e: Exception) {
            Log.e(TAG, "Error sending codec capabilities: ${e.message}")
        }
    }

    suspend fun sendCenteringSignal() = withContext(Dispatchers.IO) {
        try {
            if (sensorSocket == null) sensorSocket = DatagramSocket()
            val json = JSONObject().put("center", true)
            val message = json.toString().toByteArray()
            val address = InetAddress.getByName(serverIp)
            val packet = DatagramPacket(message, message.size, address, framePort)
            sensorSocket?.send(packet)
        } catch (e: Exception) {
            Log.e(TAG, "Error sending centering signal: ${e.message}")
        }
    }

    suspend fun sendCameraFrame(jpegData: ByteArray) = withContext(Dispatchers.IO) {
        /* 
        Archived camera streaming to server as per requirements
        try {
            if (cameraSocket == null) cameraSocket = DatagramSocket()
            val address = InetAddress.getByName(serverIp)
            
            val frameId = outgoingFrameId++
            val maxChunkSize = 32000 
            val totalFragments = Math.ceil(jpegData.size.toDouble() / maxChunkSize).toInt()

            for (i in 0 until totalFragments) {
                val offset = i * maxChunkSize
                val length = Math.min(maxChunkSize, jpegData.size - offset)
                
                val headerSize = 14
                val packetData = ByteArray(headerSize + length)
                val bb = ByteBuffer.wrap(packetData).order(ByteOrder.LITTLE_ENDIAN)
                
                bb.put(MAGIC)
                bb.put(1.toByte()) // Type 1: Video
                bb.putInt(frameId)
                bb.put(0.toByte()) // Eye 0
                bb.putShort(totalFragments.toShort())
                bb.putShort(i.toShort())
                
                System.arraycopy(jpegData, offset, packetData, headerSize, length)
                
                val packet = DatagramPacket(packetData, packetData.size, address, cameraPort)
                cameraSocket?.send(packet)
            }
        } catch (e: Exception) {
            Log.e(TAG, "Error sending camera frame: ${e.message}")
        }
        */
    }

    suspend fun startFrameReceiver(decoder: H264Decoder? = null, onUpdate: (FrameUpdate) -> Unit) = coroutineScope {
        isRunning = true
        h264Decoder = decoder
        Log.d(TAG, "Starting frame receiver (USB auto-detect)")
        
        // Reset FPS counters
        incomingFrameCount = 0
        decodedFrameCount = 0
        lastFpsUpdateTime = System.currentTimeMillis()

        // FPS update coroutine - more frequent for better responsiveness
        launch(Dispatchers.Default) {
            while (isRunning) {
                delay(200) // Update every 200ms instead of 1000ms
                val currentTime = System.currentTimeMillis()
                val elapsedSeconds = (currentTime - lastFpsUpdateTime) / 1000f
                if (elapsedSeconds > 0) {
                    incomingFps = incomingFrameCount / elapsedSeconds
                    decodedFps = decodedFrameCount / elapsedSeconds
                    incomingFrameCount = 0
                    decodedFrameCount = 0
                    lastFpsUpdateTime = currentTime
                    Log.d(TAG, "FPS - Incoming: %.1f, Decoded: %.1f".format(incomingFps, decodedFps))
                }
            }
        }

        // Decoder Worker Thread
        val decoderJob = launch(Dispatchers.Default) {
            for (frameData in decodeChannel) {
                if (!isRunning) break
                processFrameData(frameData, onUpdate)
            }
        }

        // Start USB/TCP transport (auto-connects, auto-reconnects)
        tcpTransport.onFrameData = { data, codec ->
            incomingFrameCount++ // Count incoming frames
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

        // Wait briefly for TCP connection attempt
        delay(1500)

        // Fallback to UDP if TCP not connected
        if (tcpTransport.currentMode != TcpTransportManager.TransportMode.USB) {
            Log.d(TAG, "USB not available, starting WiFi (UDP) fallback")
            activeTransport = "WiFi"
            onTransportChanged?.invoke(activeTransport)

            withContext(Dispatchers.IO) {
                try {
                    frameSocket = DatagramSocket(framePort).apply {
                        receiveBufferSize = 2 * 1024 * 1024
                    }
                    sendCodecCapabilities()

                    val buffer = ByteArray(65535)
                    while (isRunning) {
                        val packet = DatagramPacket(buffer, buffer.size)
                        try {
                            frameSocket?.receive(packet)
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
            // USB mode: keep decoder job running, no UDP needed
            // The coroutineScope will keep this alive
        }
    }

    private fun isBinaryPacket(packet: DatagramPacket): Boolean {
        if (packet.length < 5) return false
        return packet.data[0] == MAGIC[0] && packet.data[1] == MAGIC[1] && 
               packet.data[2] == MAGIC[2] && packet.data[3] == MAGIC[3]
    }

    private fun handleBinaryPacket(packet: DatagramPacket) {
        val bb = ByteBuffer.wrap(packet.data, 0, packet.length).order(ByteOrder.BIG_ENDIAN)
        bb.position(4) // Skip Magic

        val type = bb.get().toInt()
        if (type != 1) return

        val codec = bb.get().toInt() // New codec type field (0 = JPEG, 1 = H.264)
        val frameId = bb.getInt()
        val eye = bb.get().toInt()
        val total = bb.getShort().toInt()
        val index = bb.getShort().toInt()

        if (total <= 0 || index >= total) return

        val dataSize = packet.length - bb.position()
        val data = ByteArray(dataSize)
        bb.get(data)

        // Optimization: Use primitive Long key (frameId | eye | codec) to avoid string allocation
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
                if (chunk == null) return // Should not happen if receivedCount == total
                if (offset + chunk.size > assemblyBuffer.size) break
                System.arraycopy(chunk, 0, assemblyBuffer, offset, chunk.size)
                offset += chunk.size
            }
            // Send a copy of the data to the channel because assemblyBuffer is shared
            val frameData = assemblyBuffer.copyOf(offset)
            
            // Notify frame received for FPS counting
            onFrameReceived?.invoke()
            
            // Route based on codec type
            val decoder = h264Decoder
            if ((FORCE_H264 || buffer.codec == 1) && decoder != null && decoder.isRunning()) {
                // H.264 codec - send to H.264 decoder (renders directly to surface)
                if (decoder.decodeFrame(frameData)) {
                    decodedFrameCount++ // Count successfully decoded frames
                }
                // H.264 renders directly to surface, no callback needed
            } else {
                // JPEG codec or H.264 not available - send to standard decoder channel
                decodeChannel.trySend(frameData)
            }
        }
    }

    private fun processFrameData(data: ByteArray, onUpdate: (FrameUpdate) -> Unit) {
        try {
            val targetBitmap = if (usingBuffer1) bitmapBuffer1 else bitmapBuffer2
            decodeOptions.inBitmap = targetBitmap
            
            // Reusing bitmap is already an optimization, but BitmapFactory is still CPU bound.
            // For true GPU decoding, MediaCodec would be required, but for JPEGs it's device-dependent.
            val decoded = try {
                BitmapFactory.decodeByteArray(data, 0, data.size, decodeOptions)
            } catch (e: Exception) {
                decodeOptions.inBitmap = null
                val newBitmap = BitmapFactory.decodeByteArray(data, 0, data.size, decodeOptions)
                if (usingBuffer1) bitmapBuffer1 = newBitmap else bitmapBuffer2 = newBitmap
                newBitmap
            }

            if (decoded != null) {
                decodedFrameCount++ // Count successfully decoded JPEG frames
                // Decouple UI update from decoding thread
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
    
    // Callback for frame received (for FPS counting regardless of codec)
    private var onFrameReceived: (() -> Unit)? = null
    
    fun setOnFrameReceived(callback: () -> Unit) {
        onFrameReceived = callback
    }

    fun stop() {
        isRunning = false
        tcpTransport.stop()
        frameSocket?.close()
        sensorSocket?.close()
        cameraSocket?.close()
        voImuSocket?.close()
        decodeChannel.close()
        videoFragments.clear()
        sensorExecutor.shutdown()
    }
}
