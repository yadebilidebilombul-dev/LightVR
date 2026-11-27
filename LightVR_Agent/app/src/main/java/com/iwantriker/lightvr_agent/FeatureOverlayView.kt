package com.iwantriker.lightvr_agent

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.PixelFormat
import android.view.SurfaceHolder
import android.view.SurfaceView
import android.util.AttributeSet

class FeatureOverlayView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null
) : SurfaceView(context, attrs), SurfaceHolder.Callback {
    private val paint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.GREEN
        style = Paint.Style.FILL
    }
    private var features: List<VisualOdometry.Feature> = emptyList()
    private var sourceWidth = 320f
    private var sourceHeight = 180f

    init {
        setZOrderOnTop(true)
        holder.setFormat(PixelFormat.TRANSLUCENT)
        holder.addCallback(this)
    }

    @Synchronized
    fun update(features: List<VisualOdometry.Feature>, width: Int = 320, height: Int = 180) {
        this.features = features
        sourceWidth = width.toFloat()
        sourceHeight = height.toFloat()
        drawFeatures()
    }

    private fun drawFeatures() {
        if (!holder.surface.isValid) return
        val canvas = holder.lockCanvas() ?: return
        try {
            canvas.drawColor(Color.TRANSPARENT, android.graphics.PorterDuff.Mode.CLEAR)
            val scaleX = width / sourceWidth
            val scaleY = height / sourceHeight
            for (feature in features) {
                canvas.drawCircle(feature.x * scaleX, feature.y * scaleY, 2.5f, paint)
            }
        } finally {
            holder.unlockCanvasAndPost(canvas)
        }
    }

    override fun surfaceCreated(holder: SurfaceHolder) = drawFeatures()
    override fun surfaceChanged(holder: SurfaceHolder, format: Int, width: Int, height: Int) = drawFeatures()
    override fun surfaceDestroyed(holder: SurfaceHolder) = Unit

    /* Keep the compiler from treating the overlay as an opaque normal View. */
    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        for (feature in features) {
            canvas.drawCircle(feature.x, feature.y, 0f, paint)
        }
    }
}
