package com.iwantriker.lightvr_agent.sensors

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.os.Handler
import android.os.HandlerThread
import android.os.Process
import com.iwantriker.lightvr_agent.protocol.WireProtocol
import java.util.concurrent.atomic.AtomicBoolean
import java.util.concurrent.atomic.AtomicLong

class ImuManager(
    context: Context,
    private val sendIntervalNs: Long = 2_000_000L, // 500 Hz
    private val onImuPacket: (packet: ByteArray, length: Int, acc: FloatArray, gyro: FloatArray, seq: Long) -> Unit
) : SensorEventListener {

    private val sensorManager = context.getSystemService(Context.SENSOR_SERVICE) as SensorManager
    private val started = AtomicBoolean(false)

    private var handlerThread: HandlerThread? = null
    private var handler: Handler? = null

    private val acc = FloatArray(3)
    private val gyro = FloatArray(3)
    private val rotVec = FloatArray(5)
    private val quatWxyz = FloatArray(4).apply { this[0] = 1f }
    private val packetBuf = ByteArray(WireProtocol.HEADER_SIZE + WireProtocol.IMU_POSE_PAYLOAD_SIZE)

    private var hasRot = false
    private var lastEmitNs = 0L
    private var seq = 0L
    private val sessionId = AtomicLong(0L)

    fun setSessionId(id: Long) {
        sessionId.set(id)
    }

    fun start() {
        if (!started.compareAndSet(false, true)) return

        val thread = HandlerThread("LightVR-IMU", Process.THREAD_PRIORITY_URGENT_DISPLAY).apply { start() }
        val h = Handler(thread.looper)
        handlerThread = thread
        handler = h

        val rotSensor = sensorManager.getDefaultSensor(Sensor.TYPE_GAME_ROTATION_VECTOR)
            ?: sensorManager.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR)
        rotSensor?.let {
            sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_FASTEST, h)
        }
        sensorManager.getDefaultSensor(Sensor.TYPE_GYROSCOPE)?.let {
            sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_FASTEST, h)
        }
        sensorManager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)?.let {
            sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_FASTEST, h)
        }
    }

    fun stop() {
        if (!started.compareAndSet(true, false)) return
        sensorManager.unregisterListener(this)
        handlerThread?.quitSafely()
        handlerThread?.join(300)
        handlerThread = null
        handler = null
    }

    override fun onSensorChanged(event: SensorEvent) {
        when (event.sensor.type) {
            Sensor.TYPE_ACCELEROMETER -> System.arraycopy(event.values, 0, acc, 0, 3)
            Sensor.TYPE_GYROSCOPE -> System.arraycopy(event.values, 0, gyro, 0, 3)
            Sensor.TYPE_ROTATION_VECTOR, Sensor.TYPE_GAME_ROTATION_VECTOR -> {
                val len = minOf(event.values.size, rotVec.size)
                System.arraycopy(event.values, 0, rotVec, 0, len)
                SensorManager.getQuaternionFromVector(quatWxyz, rotVec)
                hasRot = true
            }
            else -> return
        }

        if (!hasRot) return
        val nowNs = System.nanoTime()
        if (nowNs - lastEmitNs < sendIntervalNs) return
        lastEmitNs = nowNs

        val s = ++seq
        WireProtocol.writeImuPosePacketInto(
            dst = packetBuf,
            seq = s,
            sessionId = sessionId.get(),
            timestampUs = nowNs / 1_000L,
            qw = quatWxyz[0],
            qx = quatWxyz[1],
            qy = quatWxyz[2],
            qz = quatWxyz[3],
            gx = gyro[0],
            gy = gyro[1],
            gz = gyro[2],
            ax = acc[0],
            ay = acc[1],
            az = acc[2],
            sensorTimestampNs = event.timestamp
        )
        onImuPacket(packetBuf, packetBuf.size, acc, gyro, s)
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) = Unit
}
