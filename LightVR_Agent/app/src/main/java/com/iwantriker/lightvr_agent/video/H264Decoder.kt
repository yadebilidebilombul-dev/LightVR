package com.iwantriker.lightvr_agent.video

import android.media.MediaCodec
import android.media.MediaFormat
import android.os.Build
import android.util.Log
import android.view.Surface
import java.nio.ByteBuffer
import java.util.ArrayDeque
import java.util.concurrent.atomic.AtomicBoolean

class H264Decoder(
    private val onDecodedFrame: () -> Unit,
    private val onRequestIdr: () -> Unit
) {
    private data class QueuedFrame(
        val data: ByteArray,
        val ptsUs: Long,
        val isKeyframe: Boolean
    )

    private val lock = Object()
    private val queueLock = Object()
    private val frameQueue = ArrayDeque<QueuedFrame>(6)
    private val running = AtomicBoolean(false)

    private var codec: MediaCodec? = null
    private var surface: Surface? = null
    private var width = 0
    private var height = 0
    private var targetFps = 90
    private var configured = false
    private var waitingForIdr = true

    private var cachedSps: ByteArray? = null
    private var cachedPps: ByteArray? = null
    private var csdSubmitted = false

    private var decodeThread: Thread? = null

    fun setSurface(newSurface: Surface?, w: Int, h: Int, fps: Int) {
        synchronized(lock) {
            surface = newSurface
            if (w > 0 && h > 0) {
                val sizeChanged = (width != w || height != h || targetFps != fps)
                width = w
                height = h
                targetFps = fps
                if (sizeChanged) {
                    cachedSps = null
                    cachedPps = null
                    csdSubmitted = false
                }
            }
            if (newSurface == null || !newSurface.isValid) {
                releaseCodecLocked()
            } else if (width > 0 && height > 0) {
                reconfigureCodecLocked()
            }
        }
        startThreadIfNeeded()
    }

    fun updateStreamFormat(w: Int, h: Int, fps: Int) {
        if (w <= 0 || h <= 0) return
        synchronized(lock) {
            if (width == w && height == h && targetFps == fps && configured) {
                return
            }
            width = w
            height = h
            targetFps = fps
            cachedSps = null
            cachedPps = null
            csdSubmitted = false
            waitingForIdr = true
            clearQueue()
            if (surface != null && surface!!.isValid) {
                reconfigureCodecLocked()
            }
        }
        onRequestIdr()
    }

    fun submitFrame(data: ByteArray, ptsUs: Long, isKeyframeHint: Boolean) {
        if (!running.get() || data.isEmpty()) return
        synchronized(queueLock) {
            if (isKeyframeHint) {
                // Fresh IDR replaces any stale queued frames immediately
                frameQueue.clear()
            } else if (frameQueue.size >= MAX_QUEUE_DEPTH) {
                frameQueue.clear()
                waitingForIdr = true
                onRequestIdr()
                return
            }
            frameQueue.addLast(QueuedFrame(data, ptsUs, isKeyframeHint))
            queueLock.notifyAll()
        }
    }

    fun resetWaitForIdr() {
        synchronized(queueLock) {
            frameQueue.clear()
        }
        waitingForIdr = true
        onRequestIdr()
    }

    fun stop() {
        running.set(false)
        synchronized(queueLock) {
            frameQueue.clear()
            queueLock.notifyAll()
        }
        decodeThread?.join(500)
        decodeThread = null
        synchronized(lock) {
            releaseCodecLocked()
            surface = null
        }
    }

    private fun clearQueue() {
        synchronized(queueLock) {
            frameQueue.clear()
        }
    }

    private fun startThreadIfNeeded() {
        if (running.compareAndSet(false, true)) {
            decodeThread = Thread({ decodeLoop() }, "LightVR-H264Decode").apply {
                priority = Thread.MAX_PRIORITY
                start()
            }
        }
    }

    private fun reconfigureCodecLocked() {
        releaseCodecLocked()
        val surf = surface ?: return
        if (!surf.isValid || width <= 0 || height <= 0) return

        try {
            val format = MediaFormat.createVideoFormat(MediaFormat.MIMETYPE_VIDEO_AVC, width, height).apply {
                setInteger(MediaFormat.KEY_OPERATING_RATE, maxOf(targetFps, 90))
                setInteger(MediaFormat.KEY_PRIORITY, 0)
                if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
                    setInteger(MediaFormat.KEY_LOW_LATENCY, 1)
                }
                val sps = cachedSps
                val pps = cachedPps
                if (sps != null) setByteBuffer("csd-0", ByteBuffer.wrap(sps))
                if (pps != null) setByteBuffer("csd-1", ByteBuffer.wrap(pps))
            }

            val mc = MediaCodec.createDecoderByType(MediaFormat.MIMETYPE_VIDEO_AVC)
            mc.configure(format, surf, null, 0)
            mc.start()
            codec = mc
            configured = true
            csdSubmitted = (cachedSps != null && cachedPps != null)
            waitingForIdr = true
            Log.i(TAG, "Configured MediaCodec ${width}x${height} @ ${targetFps}fps")
        } catch (t: Throwable) {
            Log.e(TAG, "Failed configuring MediaCodec ${width}x${height}", t)
            releaseCodecLocked()
        }
    }

    private fun releaseCodecLocked() {
        configured = false
        csdSubmitted = false
        waitingForIdr = true
        val mc = codec
        codec = null
        if (mc != null) {
            try {
                mc.stop()
            } catch (_: Throwable) {
            }
            try {
                mc.release()
            } catch (_: Throwable) {
            }
        }
    }

    private fun decodeLoop() {
        val bufInfo = MediaCodec.BufferInfo()
        while (running.get()) {
            val next: QueuedFrame? = synchronized(queueLock) {
                while (running.get() && frameQueue.isEmpty()) {
                    queueLock.wait(100)
                }
                if (!running.get()) null else frameQueue.pollFirst()
            }
            if (next == null) continue

            val parsed = H264AnnexBParser.parse(next.data)
            val hasNewCsd = (parsed.sps != null || parsed.pps != null)
            if (parsed.sps != null) cachedSps = parsed.sps
            if (parsed.pps != null) cachedPps = parsed.pps

            val isIdr = next.isKeyframe || parsed.containsIdr
            if (waitingForIdr && !isIdr) {
                continue
            }

            synchronized(lock) {
                val mc = codec
                val surf = surface
                if (!configured || mc == null || surf == null || !surf.isValid) {
                    return@synchronized
                }

                try {
                    if ((hasNewCsd || !csdSubmitted) && cachedSps != null && cachedPps != null) {
                        val csdBytes = ByteArray(cachedSps!!.size + cachedPps!!.size)
                        System.arraycopy(cachedSps!!, 0, csdBytes, 0, cachedSps!!.size)
                        System.arraycopy(cachedPps!!, 0, csdBytes, cachedSps!!.size, cachedPps!!.size)
                        if (queueBuffer(mc, csdBytes, next.ptsUs, MediaCodec.BUFFER_FLAG_CODEC_CONFIG)) {
                            csdSubmitted = true
                        }
                    }

                    if (!csdSubmitted) {
                        waitingForIdr = true
                        onRequestIdr()
                        return@synchronized
                    }

                    if (parsed.payloadWithoutCsd.isNotEmpty()) {
                        val flags = if (isIdr) MediaCodec.BUFFER_FLAG_KEY_FRAME else 0
                        if (queueBuffer(mc, parsed.payloadWithoutCsd, next.ptsUs, flags)) {
                            if (isIdr) waitingForIdr = false
                        }
                    }

                    drainOutput(mc, bufInfo)
                } catch (e: Throwable) {
                    Log.w(TAG, "Decode cycle error, reconfiguring decoder: ${e.message}")
                    waitingForIdr = true
                    reconfigureCodecLocked()
                    onRequestIdr()
                }
            }
        }
    }

    private fun queueBuffer(mc: MediaCodec, bytes: ByteArray, ptsUs: Long, flags: Int): Boolean {
        val idx = mc.dequeueInputBuffer(INPUT_TIMEOUT_US)
        if (idx < 0) return false
        val buf = mc.getInputBuffer(idx) ?: return false
        buf.clear()
        buf.put(bytes)
        mc.queueInputBuffer(idx, 0, bytes.size, ptsUs, flags)
        return true
    }

    private fun drainOutput(mc: MediaCodec, info: MediaCodec.BufferInfo) {
        while (true) {
            val outIdx = mc.dequeueOutputBuffer(info, OUTPUT_TIMEOUT_US)
            when {
                outIdx >= 0 -> {
                    val render = (info.size > 0) && (surface?.isValid == true)
                    mc.releaseOutputBuffer(outIdx, render)
                    if (render) {
                        onDecodedFrame()
                    }
                }
                outIdx == MediaCodec.INFO_OUTPUT_FORMAT_CHANGED -> {
                    Log.i(TAG, "MediaCodec output format changed: ${mc.outputFormat}")
                }
                else -> break
            }
        }
    }

    companion object {
        private const val TAG = "LightVR-H264Decoder"
        private const val INPUT_TIMEOUT_US = 8_000L
        private const val OUTPUT_TIMEOUT_US = 2_000L
        private const val MAX_QUEUE_DEPTH = 4
    }
}
