package com.iwantriker.lightvr_agent

import android.Manifest
import android.content.pm.PackageManager
import android.graphics.Bitmap
import android.graphics.Color
import android.graphics.Matrix
import android.graphics.Paint
import android.os.Bundle
import android.util.Log
import android.view.MotionEvent
import android.view.SurfaceHolder
import android.view.SurfaceView
import android.view.View
import android.widget.RelativeLayout
import android.widget.TextView
import androidx.appcompat.app.AppCompatActivity
import androidx.core.app.ActivityCompat
import androidx.core.content.ContextCompat
import androidx.lifecycle.lifecycleScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.GlobalScope
import kotlinx.coroutines.launch

class MainActivity : AppCompatActivity() {

    private lateinit var stereoSurface: SurfaceView
    private lateinit var cameraPreview: SurfaceView
    private lateinit var fpsTextView: TextView
    private lateinit var statusTextView: TextView
    private lateinit var transportTextView: TextView
    private lateinit var cameraFpsTextView: TextView
    private lateinit var odometryTextView: TextView
    private lateinit var networkFpsTextView: TextView
    private lateinit var featureOverlay: FeatureOverlayView
    private lateinit var sensorDataManager: SensorDataManager
    private lateinit var cameraManager: CameraManager
    private val visualOdometry = VisualOdometry()
    private val networkManager = NetworkManager()
    private val h264Decoder = H264Decoder()
    private val drawPaint = Paint().apply { isFilterBitmap = true }

    private val CAMERA_PERMISSION_CODE = 100
    
    // Flag to run the camera process in background
    private val useCamera = false
    // Flag to enable/disable projection to the screen (set to false for max performance)
    private val showCameraPreview = false

    private var frameCount = 0
    private var lastFpsTimestamp = 0L
    private var currentFps = 0
    private var lastFrameReceivedTime = 0L

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        setContentView(R.layout.activity_main)

        stereoSurface = findViewById(R.id.stereoSurface)
        cameraPreview = findViewById(R.id.cameraPreview)
        cameraPreview.setZOrderMediaOverlay(true)
        featureOverlay = findViewById(R.id.featureOverlay)
        
        fpsTextView = findViewById(R.id.fpsCounter)
        statusTextView = findViewById(R.id.statusIndicator)
        transportTextView = findViewById(R.id.transportIndicator)
        cameraFpsTextView = findViewById(R.id.cameraFpsCounter)
        odometryTextView = findViewById(R.id.odometryCounter)
        networkFpsTextView = findViewById(R.id.networkFpsCounter)

        fpsTextView.visibility = View.VISIBLE
        // Keep Cam FPS counter visible to monitor background process performance
        cameraFpsTextView.visibility = if (useCamera) View.VISIBLE else View.GONE
        // Hide the actual preview surface if projection is disabled
        cameraPreview.visibility = if (showCameraPreview) View.VISIBLE else View.GONE

        sensorDataManager = SensorDataManager(this) { json ->
            // Send sensor data via single-threaded executor to avoid race conditions with rendering
            networkManager.sendSensorDataSync(json)
        }

        cameraManager = CameraManager(this, lifecycleScope).apply {
            isPreviewEnabled = showCameraPreview
        }

        cameraPreview.holder.addCallback(object : SurfaceHolder.Callback {
            override fun surfaceCreated(holder: SurfaceHolder) {
                Log.i("MainActivity", "Camera Surface created")
                holder.setFixedSize(1280, 720)
            }
            
            override fun surfaceChanged(holder: SurfaceHolder, format: Int, width: Int, height: Int) {
                Log.i("MainActivity", "Camera Surface changed to ${width}x${height}")
                if (width == 1280 && height == 720) {
                    if (useCamera && showCameraPreview && ContextCompat.checkSelfPermission(this@MainActivity, Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED) {
                        cameraManager.start(holder.surface,
                            onFrameInfo = { _, interval -> updateCameraFps(interval) },
                            onImage = ::processCameraImage)
                    }
                }
            }

            override fun surfaceDestroyed(holder: SurfaceHolder) {
                Log.i("MainActivity", "Camera Surface destroyed")
                cameraManager.stop()
            }
        })

        // Set up stereo surface callback for H.264 decoder
        stereoSurface.holder.addCallback(object : SurfaceHolder.Callback {
            override fun surfaceCreated(holder: SurfaceHolder) {
                Log.i("MainActivity", "Stereo Surface created")
                holder.setFixedSize(1080, 2400)
                h264Decoder.setSurface(holder.surface)
                
                // Start H.264 decoder when surface is ready
                if (h264Decoder.start()) {
                    Log.i("MainActivity", "H.264 decoder started successfully")
                } else {
                    Log.e("MainActivity", "Failed to start H.264 decoder")
                }
            }
            
            override fun surfaceChanged(holder: SurfaceHolder, format: Int, width: Int, height: Int) {
                Log.i("MainActivity", "Stereo Surface changed to ${width}x${height}")
                // H.264 decoder will handle surface changes automatically
            }

            override fun surfaceDestroyed(holder: SurfaceHolder) {
                Log.i("MainActivity", "Stereo Surface destroyed")
                h264Decoder.stop()
            }
        })

        lifecycleScope.launch {
            networkManager.onTransportChanged = { transport ->
                lifecycleScope.launch(Dispatchers.Main) {
                    val color = if (transport == "USB") 0xFF00FF00.toInt() else 0xFF00BFFF.toInt()
                    transportTextView.setTextColor(color)
                    transportTextView.text = "Transport: $transport"
                }
            }
            networkManager.setOnFrameReceived {
                updateFps()
                lastFrameReceivedTime = System.currentTimeMillis()
                updateStatus("Connected - Receiving frames")
            }
            networkManager.startFrameReceiver(h264Decoder) { update ->
                // H.264 decoder renders directly to surface, so only draw JPEG fallback
                if (update.frame != null && !update.isH264) {
                    drawToSurface(update.frame)
                }
            }
        }

        // Start status checker coroutine
        lifecycleScope.launch {
            while (true) {
                kotlinx.coroutines.delay(1000)
                val timeSinceLastFrame = System.currentTimeMillis() - lastFrameReceivedTime
                if (timeSinceLastFrame > 2000) {
                    updateStatus("Connected - No frames (${timeSinceLastFrame / 1000}s)")
                }
            }
        }
        
        // Start network FPS display updater
        lifecycleScope.launch {
            while (true) {
                kotlinx.coroutines.delay(500) // Update every 500ms
                networkFpsTextView.text = "Net: In: %.0f FPS, Out: %.0f FPS".format(
                    networkManager.incomingFps, 
                    networkManager.decodedFps
                )
            }
        }

        findViewById<RelativeLayout>(R.id.activity_main).setOnTouchListener { _, event ->
            if (event.action == MotionEvent.ACTION_DOWN) {
                lifecycleScope.launch {
                    networkManager.sendCenteringSignal()
                }
            }
            false
        }
    }

    private fun processCameraImage(image: android.media.Image) {
        val imageTimestamp = image.timestamp
        try {
            val imu = sensorDataManager.snapshot()
            val result = visualOdometry.process(
                image,
                imu.accelerationWorld,
                imu.gyroDevice,
                imageTimestamp
            ) ?: return
            runOnUiThread {
                featureOverlay.update(result.features)
                odometryTextView.text = "VO FPS: %.1f\nXYZ: %.2f  %.2f  %.2f m\nV: %.2f  %.2f  %.2f m/s".format(
                    result.frameFps, result.x, result.y, result.z,
                    result.visualVelocity[0], result.visualVelocity[1], result.visualVelocity[2])
            }
            lifecycleScope.launch(Dispatchers.IO) {
                networkManager.sendVisualPose(imageTimestamp, result.x, result.y, result.z)
            }
        } finally {
            image.close()
        }
    }

    private fun updateCameraFps(interval: Long) {
        if (interval <= 0) return
        val fps = 1_000_000_000.0 / interval
        lifecycleScope.launch(Dispatchers.Main) {
            cameraFpsTextView.text = "Cam FPS: %.1f".format(fps)
        }
    }

    private fun drawToSurface(bitmap: Bitmap) {
        val holder = stereoSurface.holder
        if (holder.surface?.isValid != true) {
            Log.w("MainActivity", "Surface not valid, skipping draw")
            return
        }
        
        val canvas = holder.lockHardwareCanvas() ?: return
        try {
            canvas.drawColor(Color.BLACK)

            val combinedStereo = if (bitmap.width > bitmap.height * 1.5f) {
                bitmap
            } else {
                bitmap
            }

            if (combinedStereo.width > combinedStereo.height * 1.5f) {
                val halfWidth = combinedStereo.width / 2
                val leftEye = Bitmap.createBitmap(combinedStereo, 0, 0, halfWidth, combinedStereo.height)
                val rightEye = Bitmap.createBitmap(combinedStereo, halfWidth, 0, halfWidth, combinedStereo.height)

                val canvasWidth = canvas.width.toFloat()
                val canvasHeight = canvas.height.toFloat()
                val leftScale = (canvasWidth / 2f / leftEye.width.toFloat()).coerceAtMost(canvasHeight / leftEye.height.toFloat())
                val rightScale = (canvasWidth / 2f / rightEye.width.toFloat()).coerceAtMost(canvasHeight / rightEye.height.toFloat())

                val leftMatrix = Matrix().apply {
                    postTranslate(-leftEye.width / 2f, -leftEye.height / 2f)
                    postScale(leftScale, leftScale)
                    postTranslate((canvasWidth * 0.25f), canvasHeight / 2f)
                }
                val rightMatrix = Matrix().apply {
                    postTranslate(-rightEye.width / 2f, -rightEye.height / 2f)
                    postScale(rightScale, rightScale)
                    postTranslate((canvasWidth * 0.75f), canvasHeight / 2f)
                }

                canvas.drawBitmap(leftEye, leftMatrix, drawPaint)
                canvas.drawBitmap(rightEye, rightMatrix, drawPaint)
            } else {
                val canvasWidth = canvas.width.toFloat()
                val canvasHeight = canvas.height.toFloat()
                val bitmapWidth = combinedStereo.width.toFloat()
                val bitmapHeight = combinedStereo.height.toFloat()

                val matrix = Matrix()
                val scale = (canvasWidth / bitmapWidth).coerceAtMost(canvasHeight / bitmapHeight)
                matrix.postTranslate(-bitmapWidth / 2f, -bitmapHeight / 2f)
                matrix.postScale(scale, scale)
                matrix.postTranslate(canvasWidth / 2f, canvasHeight / 2f)
                canvas.drawBitmap(combinedStereo, matrix, drawPaint)
            }
        } catch (e: Exception) {
            Log.e("MainActivity", "Draw error", e)
        } finally {
            holder.unlockCanvasAndPost(canvas)
        }
    }

    private fun updateFps() {
        frameCount++
        val currentTime = System.currentTimeMillis()
        if (currentTime - lastFpsTimestamp >= 1000) {
            currentFps = frameCount
            frameCount = 0
            lastFpsTimestamp = currentTime
            lifecycleScope.launch(Dispatchers.Main) {
                fpsTextView.text = "Decoder FPS: $currentFps"
            }
        }
    }

    private fun updateStatus(status: String) {
        lifecycleScope.launch(Dispatchers.Main) {
            statusTextView.text = "Status: $status"
        }
    }

    override fun onResume() {
        super.onResume()
        sensorDataManager.start()
        
        if (useCamera && ContextCompat.checkSelfPermission(this, Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED) {
            if (!showCameraPreview) {
                // Start camera in background immediately if preview is disabled
                cameraManager.start(null,
                    onFrameInfo = { _, interval -> updateCameraFps(interval) },
                    onImage = ::processCameraImage)
            }
        } else if (useCamera && ContextCompat.checkSelfPermission(this, Manifest.permission.CAMERA) != PackageManager.PERMISSION_GRANTED) {
            ActivityCompat.requestPermissions(this, arrayOf(Manifest.permission.CAMERA), CAMERA_PERMISSION_CODE)
        }
    }

    override fun onPause() {
        super.onPause()
        sensorDataManager.stop()
        cameraManager.stop()
    }

    override fun onDestroy() {
        super.onDestroy()
        networkManager.stop()
        h264Decoder.stop()
    }
}
