package com.iwantriker.lightvr_agent

import android.media.Image
import kotlin.math.abs
import kotlin.math.ln
import kotlin.math.sqrt

/** Lightweight grayscale corner detector and patch tracker for the camera preview. */
class VisualOdometry {
    data class Feature(val x: Float, val y: Float)
    data class Result(
        val features: List<Feature>,
        val x: Float,
        val y: Float,
        val z: Float,
        val visualVelocity: FloatArray,
        val frameFps: Float
    )

    private data class PreviousFrame(val pixels: ByteArray, val width: Int, val height: Int)

    private var previous: PreviousFrame? = null
    private var positionX = 0f
    private var positionY = 0f
    private var positionZ = 0f
    private var lastTimestampNs = 0L
    private var frames = 0
    private var fpsStartMs = 0L
    private var fps = 0f
    private val filter = VisualOdometryFilter()

    fun process(image: Image, accelerationWorld: FloatArray, gyroDevice: FloatArray, timestampNs: Long): Result? {
        val plane = image.planes.firstOrNull() ?: return null
        val width = image.width
        val height = image.height
        val pixels = copyLuma(plane, width, height)
        val old = previous
        val features = detectCorners(pixels, width, height)

        val dt = if (lastTimestampNs == 0L) 0f else
            ((timestampNs - lastTimestampNs).coerceAtLeast(0L) / 1_000_000_000f).coerceAtMost(0.2f)
        val visualVelocity = if (old != null && old.width == width && old.height == height && dt > 0f) {
            val motion = track(old.pixels, pixels, width, height, detectCorners(old.pixels, width, height), gyroDevice, dt)
            val focalPixels = width * 0.9f
            floatArrayOf(
                -motion.dx * 1.5f / focalPixels / dt,
                motion.dy * 1.5f / focalPixels / dt,
                -ln(motion.scale.coerceIn(0.85f, 1.15f)) * 1.5f / dt
            )
        } else null
        val state = filter.update(accelerationWorld, visualVelocity, if (dt > 0f) dt else 0.016f)

        previous = PreviousFrame(pixels, width, height)
        lastTimestampNs = timestampNs
        frames++
        val now = System.currentTimeMillis()
        if (fpsStartMs == 0L) fpsStartMs = now
        if (now - fpsStartMs >= 1000L) {
            fps = frames * 1000f / (now - fpsStartMs)
            frames = 0
            fpsStartMs = now
        }
        return Result(features, state.x, state.y, state.z, visualVelocity ?: floatArrayOf(0f, 0f, 0f), fps)
    }

    fun reset() {
        previous = null
        lastTimestampNs = 0L
        filter.reset()
    }

    private fun copyLuma(plane: android.media.Image.Plane, width: Int, height: Int): ByteArray {
        val source = plane.buffer
        val output = ByteArray(width * height)
        val rowStride = plane.rowStride
        val pixelStride = plane.pixelStride
        for (y in 0 until height) {
            for (x in 0 until width) {
                val index = y * rowStride + x * pixelStride
                output[y * width + x] = if (index < source.limit()) source.get(index) else 0
            }
        }
        return output
    }

    private fun detectCorners(pixels: ByteArray, width: Int, height: Int): List<Feature> {
        val candidates = ArrayList<Pair<Int, Feature>>()
        for (y in 5 until height - 5 step 3) {
            for (x in 5 until width - 5 step 3) {
                val gx = abs(gray(pixels, width, x + 2, y) - gray(pixels, width, x - 2, y))
                val gy = abs(gray(pixels, width, x, y + 2) - gray(pixels, width, x, y - 2))
                val score = gx * gy
                if (score > 900) candidates += score to Feature(x.toFloat(), y.toFloat())
            }
        }
        return candidates.sortedByDescending { it.first }
            .map { it.second }
            .filterWithDistance(12f, 80)
    }

    private data class Motion(val dx: Float, val dy: Float, val scale: Float)

    private fun track(
        old: ByteArray,
        current: ByteArray,
        width: Int,
        height: Int,
        points: List<Feature>,
        gyro: FloatArray,
        dt: Float
    ): Motion {
        val tracks = ArrayList<Triple<Feature, Float, Float>>()
        val focalPixels = width * 0.9f
        val centerX = width / 2f
        val centerY = height / 2f
        for (point in points.take(50)) {
            var bestError = Long.MAX_VALUE
            var bestDx = 0
            var bestDy = 0
            for (dy in -6..6) for (dx in -6..6) {
                var error = 0L
                for (oy in -2..2) for (ox in -2..2) {
                    val x = point.x.toInt() + ox
                    val y = point.y.toInt() + oy
                    val nx = x + dx
                    val ny = y + dy
                    if (x < 2 || y < 2 || nx < 2 || ny < 2 || x >= width - 2 || nx >= width - 2 || y >= height - 2 || ny >= height - 2) continue
                    error += abs(gray(old, width, x, y) - gray(current, width, nx, ny)).toLong()
                }
                if (error < bestError) {
                    bestError = error
                    bestDx = dx
                    bestDy = dy
                }
            }
            if (bestError < 5000) {
                // Remove the image motion predicted by gyro: yaw/pitch cause translation-like flow,
                // while roll causes a radius-dependent tangential flow around the optical center.
                val rotationDx = focalPixels * gyro.getOrElse(1) { 0f } * dt -
                    gyro.getOrElse(2) { 0f } * (point.y - centerY)
                val rotationDy = -focalPixels * gyro.getOrElse(0) { 0f } * dt +
                    gyro.getOrElse(2) { 0f } * (point.x - centerX)
                tracks += Triple(point, bestDx - rotationDx, bestDy - rotationDy)
            }
        }
        if (tracks.isEmpty()) return Motion(0f, 0f, 1f)
        val medianDx = tracks.map { it.second }.sorted()[tracks.size / 2]
        val medianDy = tracks.map { it.third }.sorted()[tracks.size / 2]
        val ratios = tracks.mapNotNull { (point, dx, dy) ->
            val oldRadius = sqrt((point.x - centerX) * (point.x - centerX) + (point.y - centerY) * (point.y - centerY))
            if (oldRadius <= 8f) null else {
                val newRadius = sqrt((point.x + dx - centerX) * (point.x + dx - centerX) +
                    (point.y + dy - centerY) * (point.y + dy - centerY))
                newRadius / oldRadius
            }
        }.sorted()
        return Motion(medianDx, medianDy, ratios.getOrNull(ratios.size / 2) ?: 1f)
    }

    private fun gray(pixels: ByteArray, width: Int, x: Int, y: Int): Int = pixels[y * width + x].toInt() and 0xff

    private fun List<Feature>.filterWithDistance(minDistance: Float, limit: Int): List<Feature> {
        val result = ArrayList<Feature>()
        for (candidate in this) {
            if (result.none { sqrt((it.x - candidate.x) * (it.x - candidate.x) + (it.y - candidate.y) * (it.y - candidate.y)) < minDistance }) {
                result += candidate
                if (result.size == limit) break
            }
        }
        return result
    }
}
