package hu.viktornagy.scout

import android.annotation.SuppressLint
import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.os.Handler
import android.os.Looper
import android.view.MotionEvent
import android.view.View
import kotlin.math.hypot
import kotlin.math.min

/**
 * Round joystick. Reports x (right = +1) and y (up = +1) every 150 ms while held,
 * so the robot's 0.4 s dead-man timer keeps being refreshed; release = stop.
 */
@SuppressLint("ViewConstructor")
class Joystick(
    ctx: Context,
    private val onMove: (Float, Float) -> Unit,
    private val onRelease: () -> Unit
) : View(ctx) {
    private var kx = 0f
    private var ky = 0f
    private var active = false
    private val ticker = Handler(Looper.getMainLooper())
    private val repeat = object : Runnable {
        override fun run() {
            if (!active) return
            onMove(kx, -ky)
            ticker.postDelayed(this, 150)
        }
    }

    private val base = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.parseColor("#0E1013") }
    private val ring = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.parseColor("#2C313A"); style = Paint.Style.STROKE; strokeWidth = 4f
    }
    private val cross = Paint().apply { color = Color.parseColor("#23272E"); strokeWidth = 3f }
    private val knob = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.parseColor("#F5A524") }

    init {
        contentDescription = "Joystick: drag to drive, release to stop"
    }

    override fun onDraw(c: Canvas) {
        val cx = width / 2f
        val cy = height / 2f
        val r = min(cx, cy) - 4f
        c.drawCircle(cx, cy, r, base)
        c.drawCircle(cx, cy, r, ring)
        c.drawLine(cx, cy - r + 14, cx, cy + r - 14, cross)
        c.drawLine(cx - r + 14, cy, cx + r - 14, cy, cross)
        val kr = r * 0.36f
        val travel = r - kr
        c.drawCircle(cx + kx * travel, cy + ky * travel, kr, knob)
    }

    @SuppressLint("ClickableViewAccessibility")
    override fun onTouchEvent(e: MotionEvent): Boolean {
        val cx = width / 2f
        val cy = height / 2f
        val r = min(cx, cy) - 4f
        val travel = r * 0.64f
        when (e.actionMasked) {
            MotionEvent.ACTION_DOWN, MotionEvent.ACTION_MOVE -> {
                var dx = (e.x - cx) / travel
                var dy = (e.y - cy) / travel
                val d = hypot(dx, dy)
                if (d > 1f) { dx /= d; dy /= d }
                kx = dx
                ky = dy
                if (!active) {
                    active = true
                    parent?.requestDisallowInterceptTouchEvent(true)
                    ticker.post(repeat)
                } else {
                    onMove(kx, -ky)
                }
            }
            MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> release()
        }
        invalidate()
        return true
    }

    fun release() {
        active = false
        ticker.removeCallbacks(repeat)
        kx = 0f
        ky = 0f
        invalidate()
        onRelease()
    }

    override fun onDetachedFromWindow() {
        super.onDetachedFromWindow()
        if (active) release()
    }
}
