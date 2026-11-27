package com.iwantriker.lightvr_agent

import kotlin.math.max
import kotlin.math.abs

/** Three independent constant-velocity Kalman filters: IMU predicts, vision corrects. */
class VisualOdometryFilter {
    data class State(val x: Float, val y: Float, val z: Float)

    private val position = FloatArray(3)
    private val velocity = FloatArray(3)
    private val covariance = FloatArray(3) { 1f }
    private var initialized = false

    fun update(acceleration: FloatArray, visualVelocity: FloatArray?, dtSeconds: Float): State {
        val dt = dtSeconds.coerceIn(0.001f, 0.2f)
        for (axis in 0..2) {
            position[axis] += velocity[axis] * dt + 0.5f * acceleration[axis] * dt * dt
            velocity[axis] += acceleration[axis] * dt
            covariance[axis] += 0.04f + abs(acceleration[axis]) * 0.01f
        }

        if (visualVelocity != null && visualVelocity.size >= 3) {
            for (axis in 0..2) {
                val measurementNoise = if (axis == 2) 0.12f else 0.06f
                val gain = covariance[axis] / (covariance[axis] + measurementNoise)
                velocity[axis] += gain * (visualVelocity[axis] - velocity[axis])
                covariance[axis] = max(0.001f, (1f - gain) * covariance[axis])
            }
            initialized = true
        }

        if (!initialized) {
            for (axis in 0..2) {
                velocity[axis] = 0f
                covariance[axis] = 1f
            }
        }
        return State(position[0], position[1], position[2])
    }

    fun reset() {
        position.fill(0f)
        velocity.fill(0f)
        covariance.fill(1f)
        initialized = false
    }
}
