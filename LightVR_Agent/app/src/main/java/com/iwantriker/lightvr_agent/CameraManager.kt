package com.iwantriker.lightvr_agent

import android.annotation.SuppressLint
import android.content.Context
import android.graphics.SurfaceTexture
import android.hardware.camera2.*
import android.media.Image
import android.media.ImageReader
import android.os.Handler
import android.os.HandlerThread
import android.util.Log
import android.util.Range
import android.util.Size
import android.view.Surface
import kotlinx.coroutines.*
import kotlinx.coroutines.channels.Channel
import java.util.concurrent.Semaphore
import java.util.concurrent.TimeUnit

class CameraManager(
    context: Context,
    private val scope: CoroutineScope
) {
    private val tag = "CameraManager"
    
    /**
     * Flag to completely disable projection to the screen while keeping the camera process running.
     * Set to false to increase performance (FPS).
     */
    var isPreviewEnabled = true

    private val cameraManager = context.getSystemService(Context.CAMERA_SERVICE) as android.hardware.camera2.CameraManager
    
    private var cameraDevice: CameraDevice? = null
    private var captureSession: CameraCaptureSession? = null
    
    private var backgroundThread: HandlerThread? = null
    private var backgroundHandler: Handler? = null

    private val cameraOpenCloseLock = Semaphore(1)
    private var frameInfoChannel: Channel<Pair<Long, Long>>? = null
    private var processingJob: Job? = null

    private var dummySurface: Surface? = null
    private var dummyTexture: SurfaceTexture? = null
    private var imageReader: ImageReader? = null

    fun start(previewSurface: Surface?, onFrameInfo: (Long, Long) -> Unit, onImage: (Image) -> Unit) {
        Log.i(tag, "Starting camera process (Preview enabled: $isPreviewEnabled)...")
        
        // Ensure clean state before starting
        stop()
        
        startBackgroundThread()
        
        // Create new channel and processing loop
        val channel = Channel<Pair<Long, Long>>(Channel.CONFLATED)
        frameInfoChannel = channel
        
        processingJob = scope.launch(Dispatchers.Default) {
            try {
                for (info in channel) {
                    onFrameInfo(info.first, info.second)
                }
            } catch (e: Exception) {
                Log.i(tag, "Processing loop stopped")
            }
        }

        val targetSurface = if (isPreviewEnabled && previewSurface != null) {
            previewSurface
        } else {
            getDummySurface()
        }
        
        openCamera(targetSurface, onImage)
    }

    private fun getDummySurface(): Surface {
        if (dummySurface == null) {
            dummyTexture = SurfaceTexture(10).apply {
                setDefaultBufferSize(1280, 720)
            }
            dummySurface = Surface(dummyTexture)
        }
        return dummySurface!!
    }

    fun stop() {
        Log.i(tag, "Stopping camera process...")
        processingJob?.cancel()
        processingJob = null
        frameInfoChannel?.close()
        frameInfoChannel = null
        imageReader?.close()
        imageReader = null
        
        closeCamera()
        stopBackgroundThread()
    }

    private fun startBackgroundThread() {
        if (backgroundThread == null) {
            backgroundThread = HandlerThread("CameraAsync").also { it.start() }
            backgroundHandler = Handler(backgroundThread!!.looper)
        }
    }

    private fun stopBackgroundThread() {
        backgroundThread?.quitSafely()
        try {
            backgroundThread?.join()
            backgroundThread = null
            backgroundHandler = null
        } catch (e: Exception) { }
    }

    @SuppressLint("MissingPermission")
    private fun openCamera(previewSurface: Surface, onImage: (Image) -> Unit) {
        val cameraId = findBackCamera() ?: "0"
        try {
            if (!cameraOpenCloseLock.tryAcquire(2500, TimeUnit.MILLISECONDS)) {
                Log.e(tag, "Could not acquire camera lock")
                return
            }
            
            cameraManager.openCamera(cameraId, object : CameraDevice.StateCallback() {
                override fun onOpened(camera: CameraDevice) {
                    cameraOpenCloseLock.release()
                    cameraDevice = camera
                    Log.i(tag, "Camera opened, creating camera session")
                    createCameraSession(previewSurface, onImage)
                }

                override fun onDisconnected(camera: CameraDevice) {
                    cameraOpenCloseLock.release()
                    camera.close()
                    cameraDevice = null
                    Log.i(tag, "Camera disconnected")
                }

                override fun onError(camera: CameraDevice, error: Int) {
                    cameraOpenCloseLock.release()
                    camera.close()
                    cameraDevice = null
                    Log.e(tag, "Camera error: $error")
                }
            }, backgroundHandler)
        } catch (e: Exception) {
            cameraOpenCloseLock.release()
            Log.e(tag, "Open failed", e)
        }
    }

    private fun findBackCamera(): String? {
        val backCameras = cameraManager.cameraIdList.mapNotNull { id ->
            val characteristics = cameraManager.getCameraCharacteristics(id)
            val facing = characteristics.get(CameraCharacteristics.LENS_FACING)
            if (facing != CameraCharacteristics.LENS_FACING_BACK) return@mapNotNull null

            val focalLength = characteristics
                .get(CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS)
                ?.minOrNull()
                ?: Float.MAX_VALUE
            id to focalLength
        }

        // The shortest focal length is the rear ultra-wide camera on this device.
        val selected = backCameras.minByOrNull { it.second }
        if (selected != null) {
            Log.i(tag, "Selected rear camera ${selected.first} with focal length ${selected.second}mm")
        }
        return selected?.first
    }

    private fun createCameraSession(previewSurface: Surface, onImage: (Image) -> Unit) {
        val device = cameraDevice ?: return
        try {
            val characteristics = cameraManager.getCameraCharacteristics(device.id)
            val map = characteristics.get(CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP)!!

            val targetSize = Size(1280, 720)
            val imageReader = ImageReader.newInstance(320, 180, android.graphics.ImageFormat.YUV_420_888, 2)
            this.imageReader = imageReader
            imageReader.setOnImageAvailableListener({ reader ->
                reader.acquireLatestImage()?.let { image -> onImage(image) }
            }, backgroundHandler)
            val availableRanges = characteristics.get(CameraCharacteristics.CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES)
                ?: emptyArray()
            val targetRange = availableRanges
                .filter { it.lower <= 30 && it.upper >= 30 }
                .minByOrNull { kotlin.math.abs(it.upper - 60) }
                ?: availableRanges.maxByOrNull { it.upper }
                ?: Range(30, 30)
            Log.i(tag, "Configuring camera session with range $targetRange for size $targetSize")
            val surfaces = listOf(previewSurface, imageReader.surface)

            device.createCaptureSession(surfaces, object : CameraCaptureSession.StateCallback() {
                override fun onConfigured(session: CameraCaptureSession) {
                    Log.i(tag, "Camera session configured successfully")
                    captureSession = session

                    try {
                        val builder = device.createCaptureRequest(CameraDevice.TEMPLATE_RECORD)
                        builder.addTarget(previewSurface)
                        builder.addTarget(imageReader.surface)
                        builder.set(CaptureRequest.CONTROL_AE_TARGET_FPS_RANGE, targetRange)
                        
                        session.setRepeatingRequest(builder.build(), object : CameraCaptureSession.CaptureCallback() {
                            private var lastTimestamp = 0L
                            override fun onCaptureCompleted(s: CameraCaptureSession, r: CaptureRequest, result: TotalCaptureResult) {
                                val ts = result.get(CaptureResult.SENSOR_TIMESTAMP) ?: return

                                if (lastTimestamp != 0L) {
                                    frameInfoChannel?.trySend(ts to (ts - lastTimestamp))
                                }
                                lastTimestamp = ts
                            }
                        }, backgroundHandler)
                        Log.i(tag, "Camera capture started")
                    } catch (e: Exception) {
                        Log.e(tag, "Failed to start capture", e)
                    }
                }

                override fun onConfigureFailed(session: CameraCaptureSession) {
                    Log.e(tag, "Camera session configuration failed")
                }
            }, backgroundHandler)

        } catch (e: Exception) {
            Log.e(tag, "Session setup failed", e)
        }
    }

    private fun closeCamera() {
        try {
            cameraOpenCloseLock.acquire()
            captureSession?.stopRepeating()
            captureSession?.close()
            captureSession = null
            cameraDevice?.close()
            cameraDevice = null
        } catch (e: Exception) {
            Log.e(tag, "Error closing", e)
        } finally {
            cameraOpenCloseLock.release()
        }
    }
}
