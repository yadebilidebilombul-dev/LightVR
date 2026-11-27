package com.iwantriker.lightvr_agent

import android.content.Context
import android.graphics.BitmapFactory
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.util.DisplayMetrics
import android.util.Log
import android.view.KeyEvent
import android.view.SurfaceHolder
import android.view.SurfaceView
import android.view.View
import android.view.WindowManager
import android.widget.Button
import android.widget.CheckBox
import android.widget.EditText
import android.widget.ImageView
import android.widget.LinearLayout
import android.widget.TextView
import android.widget.Toast
import androidx.appcompat.app.AppCompatActivity
import androidx.core.view.WindowCompat
import androidx.core.view.WindowInsetsCompat
import androidx.core.view.WindowInsetsControllerCompat
import com.iwantriker.lightvr_agent.protocol.WireProtocol
import com.iwantriker.lightvr_agent.sensors.ImuManager
import com.iwantriker.lightvr_agent.transport.TransportClient
import com.iwantriker.lightvr_agent.video.H264Decoder
import java.util.concurrent.Executors
import java.util.concurrent.atomic.AtomicInteger
import java.util.concurrent.atomic.AtomicLong

class MainActivity : AppCompatActivity() {

    private lateinit var rootContainer: View
    private lateinit var h264SurfaceView: SurfaceView
    private lateinit var jpegImageView: ImageView
    private lateinit var waitingOverlay: LinearLayout
    private lateinit var hudStatusText: TextView
    private lateinit var controlsOverlay: LinearLayout
    private lateinit var hudDetailText: TextView
    private lateinit var editManualIp: EditText
    private lateinit var chkVoMirror: CheckBox

    private lateinit var transportClient: TransportClient
    private lateinit var h264Decoder: H264Decoder
    private lateinit var imuManager: ImuManager

    private val jpegExecutor = Executors.newSingleThreadExecutor { r ->
        Thread(r, "LightVR-JpegDecode").apply { isDaemon = true }
    }
    private val uiHandler = Handler(Looper.getMainLooper())
    private val rxFramesWindow = AtomicInteger(0)
    private val decodedFramesWindow = AtomicInteger(0)
    private val rxBytesWindow = AtomicLong(0L)
    private val totalFramesDecoded = AtomicLong(0L)

    private var screenW = 2400
    private var screenH = 1080
    private var refreshHz = 90
    private var activeCodec = WireProtocol.CODEC_H264
    private var hudVisible = true
    private var latestStats = TransportClient.Stats()
    private var surfaceReady = false

    private val hudRunnable = object : Runnable {
        override fun run() {
            updateHud()
            uiHandler.postDelayed(this, 500L)
        }
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        setContentView(R.layout.activity_main)
        enableImmersiveFullscreen()
        detectDisplayGeometry()

        rootContainer = findViewById(R.id.rootContainer)
        h264SurfaceView = findViewById(R.id.h264SurfaceView)
        jpegImageView = findViewById(R.id.jpegImageView)
        waitingOverlay = findViewById(R.id.waitingOverlay)
        hudStatusText = findViewById(R.id.hudStatusText)
        controlsOverlay = findViewById(R.id.controlsOverlay)
        hudDetailText = findViewById(R.id.hudDetailText)
        editManualIp = findViewById(R.id.editManualIp)
        chkVoMirror = findViewById(R.id.chkVoMirror)

        val prefs = getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE)
        val savedIp = prefs.getString(KEY_MANUAL_IP, "") ?: ""
        val savedVo = prefs.getBoolean(KEY_VO_MIRROR, false)
        editManualIp.setText(savedIp)
        chkVoMirror.isChecked = savedVo

        h264Decoder = H264Decoder(
            onDecodedFrame = {
                decodedFramesWindow.incrementAndGet()
                val total = totalFramesDecoded.incrementAndGet()
                if (total == 1L) {
                    runOnUiThread {
                        waitingOverlay.visibility = View.GONE
                        setHudVisible(false)
                    }
                }
            },
            onRequestIdr = {
                if (::transportClient.isInitialized) {
                    transportClient.requestIdr(0L, WireProtocol.IDR_REASON_DECODER_INIT)
                }
            }
        )

        transportClient = TransportClient(
            context = this,
            screenWidth = screenW,
            screenHeight = screenH,
            refreshRateHz = refreshHz,
            onStreamConfig = { cfg ->
                runOnUiThread {
                    switchActiveCodecView(cfg.activeCodec)
                }
                if (cfg.activeCodec == WireProtocol.CODEC_H264) {
                    h264Decoder.updateStreamFormat(cfg.streamWidth, cfg.streamHeight, cfg.targetFps)
                }
                imuManager.setSessionId(transportClient.activeSessionIdValue())
            },
            onVideoFrame = { hdr, payload ->
                handleVideoFrame(hdr, payload)
            },
            onStatusChanged = { stats ->
                latestStats = stats
                imuManager.setSessionId(transportClient.activeSessionIdValue())
                if (stats.activeTransport == WireProtocol.TRANSPORT_UNKNOWN) {
                    runOnUiThread { waitingOverlay.visibility = View.VISIBLE }
                }
            }
        )

        imuManager = ImuManager(this) { packet, len, acc, gyro, seq ->
            transportClient.sendImuPacket(packet, len, acc, gyro, seq)
        }

        h264SurfaceView.holder.addCallback(object : SurfaceHolder.Callback {
            override fun surfaceCreated(holder: SurfaceHolder) {
                surfaceReady = true
                val w = if (latestStats.streamWidth > 0) latestStats.streamWidth else screenW
                val h = if (latestStats.streamHeight > 0) latestStats.streamHeight else screenH
                h264Decoder.setSurface(holder.surface, w, h, latestStats.targetFps)
                transportClient.requestIdr(0L, WireProtocol.IDR_REASON_DECODER_INIT)
            }

            override fun surfaceChanged(holder: SurfaceHolder, format: Int, width: Int, height: Int) {
                if (surfaceReady && activeCodec == WireProtocol.CODEC_H264) {
                    val w = if (latestStats.streamWidth > 0) latestStats.streamWidth else screenW
                    val h = if (latestStats.streamHeight > 0) latestStats.streamHeight else screenH
                    h264Decoder.setSurface(holder.surface, w, h, latestStats.targetFps)
                }
            }

            override fun surfaceDestroyed(holder: SurfaceHolder) {
                surfaceReady = false
                h264Decoder.setSurface(null, 0, 0, latestStats.targetFps)
            }
        })

        // Tap anywhere outside interactive controls to toggle VR HUD cleanly
        val toggleHudClick = View.OnClickListener {
            setHudVisible(!hudVisible)
        }
        rootContainer.setOnClickListener(toggleHudClick)
        h264SurfaceView.setOnClickListener(toggleHudClick)
        jpegImageView.setOnClickListener(toggleHudClick)
        waitingOverlay.setOnClickListener(toggleHudClick)

        findViewById<Button>(R.id.btnRecenter).setOnClickListener {
            triggerRecenter()
        }
        findViewById<Button>(R.id.btnReconnect).setOnClickListener {
            transportClient.forceReconnect()
            h264Decoder.resetWaitForIdr()
            Toast.makeText(this, "Reconnecting...", Toast.LENGTH_SHORT).show()
        }
        findViewById<Button>(R.id.btnApplyIp).setOnClickListener {
            val ip = editManualIp.text.toString().trim()
            prefs.edit().putString(KEY_MANUAL_IP, ip).apply()
            transportClient.setManualIp(ip)
            Toast.makeText(this, if (ip.isEmpty()) "Auto discovery only" else "PC IP set: $ip", Toast.LENGTH_SHORT).show()
        }
        chkVoMirror.setOnCheckedChangeListener { _, isChecked ->
            prefs.edit().putBoolean(KEY_VO_MIRROR, isChecked).apply()
            transportClient.setVoMirrorEnabled(isChecked)
        }

        transportClient.start(savedIp.takeIf { it.isNotEmpty() }, savedVo)
        imuManager.start()
        uiHandler.post(hudRunnable)
    }

    override fun onWindowFocusChanged(hasFocus: Boolean) {
        super.onWindowFocusChanged(hasFocus)
        if (hasFocus) enableImmersiveFullscreen()
    }

    override fun onKeyDown(keyCode: Int, event: KeyEvent?): Boolean {
        if (keyCode == KeyEvent.KEYCODE_VOLUME_DOWN || keyCode == KeyEvent.KEYCODE_VOLUME_UP) {
            triggerRecenter()
            return true
        }
        return super.onKeyDown(keyCode, event)
    }

    override fun onDestroy() {
        uiHandler.removeCallbacks(hudRunnable)
        imuManager.stop()
        transportClient.stop()
        h264Decoder.stop()
        jpegExecutor.shutdownNow()
        super.onDestroy()
    }

    private fun triggerRecenter() {
        if (::transportClient.isInitialized) {
            transportClient.sendRecenter()
            Toast.makeText(this, "View recentered", Toast.LENGTH_SHORT).show()
        }
    }

    private fun handleVideoFrame(hdr: WireProtocol.PacketHeader, payload: ByteArray) {
        rxFramesWindow.incrementAndGet()
        rxBytesWindow.addAndGet(payload.size.toLong())

        if (hdr.subType != activeCodec) {
            runOnUiThread { switchActiveCodecView(hdr.subType) }
        }

        if (hdr.subType == WireProtocol.CODEC_H264) {
            val isIdr = (hdr.flags and WireProtocol.VIDEO_FLAG_KEYFRAME) != 0
            h264Decoder.submitFrame(payload, hdr.timestampUs, isIdr)
        } else if (hdr.subType == WireProtocol.CODEC_JPEG) {
            jpegExecutor.execute {
                val bmp = BitmapFactory.decodeByteArray(payload, 0, payload.size)
                if (bmp != null) {
                    decodedFramesWindow.incrementAndGet()
                    val first = totalFramesDecoded.incrementAndGet() == 1L
                    runOnUiThread {
                        waitingOverlay.visibility = View.GONE
                        jpegImageView.setImageBitmap(bmp)
                        if (first) setHudVisible(false)
                    }
                }
            }
        }
    }

    private fun switchActiveCodecView(codec: Int) {
        activeCodec = codec
        if (codec == WireProtocol.CODEC_JPEG) {
            h264SurfaceView.visibility = View.GONE
            jpegImageView.visibility = View.VISIBLE
        } else {
            jpegImageView.visibility = View.GONE
            h264SurfaceView.visibility = View.VISIBLE
        }
    }

    private fun setHudVisible(visible: Boolean) {
        hudVisible = visible
        Log.i(TAG, "HUD visible=$visible")
        val vis = if (visible) View.VISIBLE else View.GONE
        hudStatusText.visibility = vis
        controlsOverlay.visibility = vis
        if (visible) {
            updateHud()
        }
    }

    private fun updateHud() {
        val rxFps = rxFramesWindow.getAndSet(0) * 2
        val decFps = decodedFramesWindow.getAndSet(0) * 2
        val bytes = rxBytesWindow.getAndSet(0L)
        if (!hudVisible) return
        val mbps = (bytes * 8.0 * 2.0) / 1_000_000.0
        val s = latestStats
        val transportStr = WireProtocol.transportName(s.activeTransport)
        val codecStr = WireProtocol.codecName(s.activeCodec)
        val resStr = if (s.streamWidth > 0) "${s.streamWidth}x${s.streamHeight}" else "${screenW}x${screenH}"

        hudStatusText.text = String.format(
            "%s • %s %s • %d/%d fps • %.1f Mbps • %dms",
            transportStr, codecStr, resStr, decFps, rxFps, mbps, s.rttMs
        )
        hudDetailText.text =
            "Links: NCM=${s.ncmIp.ifEmpty { "-" }} | ADB=${if (s.adbConnected) "OK" else "-"} | WiFi=${s.wifiIp.ifEmpty { "-" }} • Tap screen to toggle HUD"
    }

    private fun detectDisplayGeometry() {
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
            val bounds = windowManager.maximumWindowMetrics.bounds
            val (w, h) = WireProtocol.canonicalLandscape(bounds.width(), bounds.height())
            screenW = w
            screenH = h
            val rate = display?.mode?.refreshRate?.toInt() ?: 90
            refreshHz = rate.coerceIn(60, 144)
        } else {
            @Suppress("DEPRECATION")
            val dm = DisplayMetrics()
            @Suppress("DEPRECATION")
            windowManager.defaultDisplay.getRealMetrics(dm)
            val (w, h) = WireProtocol.canonicalLandscape(dm.widthPixels, dm.heightPixels)
            screenW = w
            screenH = h
            @Suppress("DEPRECATION")
            val rate = windowManager.defaultDisplay.refreshRate.toInt()
            refreshHz = rate.coerceIn(60, 144)
        }
    }

    private fun enableImmersiveFullscreen() {
        WindowCompat.setDecorFitsSystemWindows(window, false)
        val controller = WindowInsetsControllerCompat(window, window.decorView)
        controller.hide(WindowInsetsCompat.Type.systemBars())
        controller.systemBarsBehavior = WindowInsetsControllerCompat.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE
    }

    companion object {
        private const val TAG = "LightVR-Main"
        private const val PREFS_NAME = "lightvr_prefs"
        private const val KEY_MANUAL_IP = "manual_pc_ip"
        private const val KEY_VO_MIRROR = "vo_mirror_8377"
    }
}
