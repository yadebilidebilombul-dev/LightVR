package com.iwantriker.lightvr_agent

import android.media.MediaCodec
import android.media.MediaCodecInfo
import android.media.MediaFormat
import android.os.Build
import android.util.Log
import android.view.Surface
import java.io.ByteArrayOutputStream

class H264Decoder {
    private val TAG = "H264Decoder"
    
    private var mediaCodec: MediaCodec? = null
    private var surface: Surface? = null
    private var isRunning = false
    private val streamBuffer = ByteArrayOutputStream()
    private var timestampOriginUs = 0L
    
    // Low-latency configuration
    private val MIME_TYPE = "video/avc"
    private val WIDTH = 1080
    private val HEIGHT = 2400
    private val FRAME_RATE = 90 // Target 90 FPS for VR
    private val I_FRAME_INTERVAL = 60 // Send I-frame every 60 frames
    
    fun setSurface(surface: Surface?) {
        this.surface = surface
        if (isRunning && surface != null) {
            // Restart decoder with new surface
            restart()
        }
    }
    
    fun start(): Boolean {
        if (isRunning) return true
        if (surface == null || !surface!!.isValid) {
            Log.e(TAG, "Cannot start H.264 decoder: output surface is unavailable")
            return false
        }

        return try {
            // Create MediaCodec for H.264 decoding
            mediaCodec = MediaCodec.createDecoderByType(MIME_TYPE)
            
            // Configure format with low-latency settings
            val format = MediaFormat.createVideoFormat(MIME_TYPE, WIDTH, HEIGHT).apply {
                setInteger(MediaFormat.KEY_COLOR_FORMAT, 
                    if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.M) {
                        MediaCodecInfo.CodecCapabilities.COLOR_FormatSurface
                    } else {
                        MediaCodecInfo.CodecCapabilities.COLOR_FormatYUV420Flexible
                    })
                setInteger(MediaFormat.KEY_WIDTH, WIDTH)
                setInteger(MediaFormat.KEY_HEIGHT, HEIGHT)
                setInteger(MediaFormat.KEY_FRAME_RATE, FRAME_RATE)
                setInteger(MediaFormat.KEY_I_FRAME_INTERVAL, I_FRAME_INTERVAL)
                
                // Low-latency settings (API 23+)
                if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.M) {
                    setInteger(MediaFormat.KEY_LOW_LATENCY, 1)
                    setInteger(MediaFormat.KEY_OPERATING_RATE, FRAME_RATE * 1000) // Operating rate in frames per 1000 seconds
                    setInteger(MediaFormat.KEY_PRIORITY, 0) // Realtime priority
                }
                
                // Profile and level for H.264
                setInteger("profile-level-id", 0x42E01F) // Profile High, Level 4.1
            }
            
            // Configure with surface for direct rendering
            mediaCodec?.configure(format, surface, null, 0)
            
            // Start the codec
            mediaCodec?.start()
            
            isRunning = true
            Log.d(TAG, "H.264 decoder started successfully")
            true
        } catch (e: Exception) {
            Log.e(TAG, "Failed to start H.264 decoder: ${e.message}", e)
            false
        }
    }
    
    fun stop() {
        if (!isRunning) return
        
        try {
            mediaCodec?.stop()
            mediaCodec?.release()
            mediaCodec = null
            isRunning = false
            streamBuffer.reset()
            timestampOriginUs = 0L
            Log.d(TAG, "H.264 decoder stopped")
        } catch (e: Exception) {
            Log.e(TAG, "Error stopping H.264 decoder: ${e.message}", e)
        }
    }
    
    fun decodeFrame(data: ByteArray): Boolean {
        if (!isRunning || mediaCodec == null) return false
        
        return try {
            // Check if this is a real frame (not just headers)
            if (data.size < 100) {
                Log.w(TAG, "Skipping tiny frame: ${data.size} bytes (likely headers only)")
                return false
            }
            
            drainOutput()
            
            val inputBufferIndex = mediaCodec!!.dequeueInputBuffer(1000) // 1ms timeout for low latency
            if (inputBufferIndex < 0) {
                // Don't log this to avoid spam at high frame rates
                return false
            }
            
            val inputBuffer = mediaCodec!!.getInputBuffer(inputBufferIndex) ?: return false
            if (data.size > inputBuffer.capacity()) {
                Log.e(TAG, "H.264 frame is too large: ${data.size} bytes")
                return false
            }
            
            inputBuffer.clear()
            inputBuffer.put(data)
            
            if (timestampOriginUs == 0L) timestampOriginUs = System.nanoTime() / 1000
            mediaCodec!!.queueInputBuffer(
                inputBufferIndex,
                0,
                data.size,
                System.nanoTime() / 1000 - timestampOriginUs,
                0
            )
            
            drainOutput()
            true
        } catch (e: Exception) {
            Log.e(TAG, "Error decoding H.264 frame: ${e.message}", e)
            false
        }
    }

    private fun queueAccessUnit(bytes: ByteArray, offset: Int, end: Int) {
        if (end <= offset) return
        drainOutput()
        val inputBufferIndex = mediaCodec!!.dequeueInputBuffer(1000) // 1ms timeout for consistency
        if (inputBufferIndex < 0) return
        val inputBuffer = mediaCodec!!.getInputBuffer(inputBufferIndex) ?: return
        val size = end - offset
        if (size > inputBuffer.capacity()) {
            Log.e(TAG, "H.264 access unit is too large: $size bytes")
            return
        }
        inputBuffer.clear()
        inputBuffer.put(bytes, offset, size)
        if (timestampOriginUs == 0L) timestampOriginUs = System.nanoTime() / 1000
        mediaCodec!!.queueInputBuffer(
            inputBufferIndex,
            0,
            size,
            System.nanoTime() / 1000 - timestampOriginUs,
            0
        )
    }

    private fun drainOutput() {
        val bufferInfo = MediaCodec.BufferInfo()
        while (true) {
            // Use try_deque with small timeout for better responsiveness
            val outputBufferIndex = mediaCodec!!.dequeueOutputBuffer(bufferInfo, 100) // 100us timeout
            if (outputBufferIndex < 0) break
            // Always render for low latency
            mediaCodec!!.releaseOutputBuffer(outputBufferIndex, true)
        }
    }

    private fun findStartCode(bytes: ByteArray, from: Int): Int {
        for (index in from until bytes.size - 3) {
            if (bytes[index].toInt() == 0 && bytes[index + 1].toInt() == 0 &&
                bytes[index + 2].toInt() == 1) return index
            if (index < bytes.size - 4 && bytes[index].toInt() == 0 && bytes[index + 1].toInt() == 0 &&
                bytes[index + 2].toInt() == 0 && bytes[index + 3].toInt() == 1) return index
        }
        return -1
    }

    private fun startCodeLength(bytes: ByteArray, offset: Int): Int {
        return if (bytes[offset + 2].toInt() == 1) 3 else 4
    }
    
    private fun restart() {
        stop()
        start()
    }
    
    fun isRunning(): Boolean = isRunning
}