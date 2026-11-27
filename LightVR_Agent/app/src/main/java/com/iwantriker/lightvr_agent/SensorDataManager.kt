package com.iwantriker.lightvr_agent

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import org.json.JSONArray
import org.json.JSONObject

class SensorDataManager(context: Context, private val onDataCollected: (JSONObject) -> Unit) : SensorEventListener {

    data class Snapshot(
        val accelerationWorld: FloatArray,
        val gyroDevice: FloatArray
    )

    private val sensorManager = context.getSystemService(Context.SENSOR_SERVICE) as SensorManager
    
    private val accValues = FloatArray(3)
    private val gyroValues = FloatArray(3)
    private val magValues = FloatArray(3)
    private val rotValues = FloatArray(5)

    private var lastSendTime = 0L
    private val sendInterval = 2_000_000L // 2ms in nanoseconds for ~500Hz

    fun start() {
        registerSensor(Sensor.TYPE_ACCELEROMETER)
        registerSensor(Sensor.TYPE_GYROSCOPE)
        registerSensor(Sensor.TYPE_MAGNETIC_FIELD)
        
        val gameRot = sensorManager.getDefaultSensor(Sensor.TYPE_GAME_ROTATION_VECTOR)
        if (gameRot != null) {
            sensorManager.registerListener(this, gameRot, SensorManager.SENSOR_DELAY_FASTEST)
        } else {
            registerSensor(Sensor.TYPE_ROTATION_VECTOR)
        }
    }

    private fun registerSensor(type: Int): Boolean {
        val sensor = sensorManager.getDefaultSensor(type)
        return if (sensor != null) {
            // Use fastest delay for maximum sensor rate
            sensorManager.registerListener(this, sensor, SensorManager.SENSOR_DELAY_FASTEST)
            true
        } else {
            false
        }
    }

    fun stop() {
        sensorManager.unregisterListener(this)
    }

    @Synchronized
    fun snapshot(): Snapshot {
        val rotation = FloatArray(9)
        val worldAcceleration = FloatArray(3)
        if (rotValues.any { it != 0f }) {
            SensorManager.getRotationMatrixFromVector(rotation, rotValues)
            for (axis in 0..2) {
                worldAcceleration[axis] = rotation[axis * 3] * accValues[0] +
                    rotation[axis * 3 + 1] * accValues[1] +
                    rotation[axis * 3 + 2] * accValues[2]
            }
            worldAcceleration[2] -= SensorManager.GRAVITY_EARTH
        } else {
            System.arraycopy(accValues, 0, worldAcceleration, 0, 3)
        }
        return Snapshot(worldAcceleration, gyroValues.copyOf())
    }

    override fun onSensorChanged(event: SensorEvent) {
        when (event.sensor.type) {
            Sensor.TYPE_ACCELEROMETER -> System.arraycopy(event.values, 0, accValues, 0, 3)
            Sensor.TYPE_GYROSCOPE -> System.arraycopy(event.values, 0, gyroValues, 0, 3)
            Sensor.TYPE_MAGNETIC_FIELD -> System.arraycopy(event.values, 0, magValues, 0, 3)
            Sensor.TYPE_ROTATION_VECTOR, Sensor.TYPE_GAME_ROTATION_VECTOR -> {
                val len = Math.min(event.values.size, 5)
                System.arraycopy(event.values, 0, rotValues, 0, len)
            }
        }
        
        val currentTime = System.nanoTime()
        if (currentTime - lastSendTime >= sendInterval) {
            lastSendTime = currentTime
            
            val json = JSONObject().apply {
                put("t", currentTime / 1_000_000) // Convert back to milliseconds for compatibility
                put("acc", JSONArray().apply { accValues.forEach { put(it.toDouble()) } })
                put("gyro", JSONArray().apply { gyroValues.forEach { put(it.toDouble()) } })
                put("mag", JSONArray().apply { magValues.forEach { put(it.toDouble()) } })
                put("rot", JSONArray().apply { rotValues.forEach { put(it.toDouble()) } })
            }
            onDataCollected(json)
        }
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) {}
}
