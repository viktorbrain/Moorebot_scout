package hu.viktornagy.scout.vision

import android.content.Context
import android.graphics.Bitmap
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.RectF
import android.view.View
import java.util.concurrent.Executors
import java.util.concurrent.atomic.AtomicBoolean
import kotlin.math.abs

/*
 * Camera AI plumbing.
 *
 * Frames from the robot (decoded JPEGs) go to VisionHub.submit(). The hub runs every
 * enabled VisionModule on one background thread, drops frames while it is busy (so the
 * camera never lags), and hands the merged detections to the overlay and to listeners.
 *
 * To add an AI feature (e.g. a TensorFlow Lite / ML Kit detector, a follow-me behaviour):
 *   1. implement VisionModule (frame-based) or push results with VisionHub.publishExternal()
 *      (for detections that come from the robot itself, like /CoreNode/obj);
 *   2. register it in MainActivity.setupVision();
 *   3. to act on detections, add a listener and drive through RobotControl.
 */

/** One detected object. Box is normalised to the frame (0..1). */
data class Detection(
    val label: String,
    val score: Float,
    val box: RectF,
    val source: String,
    val color: Int = Color.parseColor("#3ECF8E")
)

/** A frame-based AI module. Runs off the main thread; must not block for long. */
interface VisionModule {
    val id: String
    val title: String
    fun process(frame: Bitmap, timestampMs: Long): List<Detection>
    fun reset() {}
}

/** What an AI behaviour may do with the robot. Implemented by MainActivity. */
interface RobotControl {
    /** forward m/s (+ = forward), turn rad/s (+ = left), side m/s. Lasts 0.4 s per call. */
    fun drive(forward: Double, turn: Double, side: Double = 0.0)
    fun stop()
    fun isConnected(): Boolean
}

class VisionHub {
    private val exec = Executors.newSingleThreadExecutor()
    private val busy = AtomicBoolean(false)
    private val modules = LinkedHashMap<String, VisionModule>()
    private val enabled = HashSet<String>()
    @Volatile private var frameDetections: List<Detection> = emptyList()
    private val external = HashMap<String, Pair<Long, List<Detection>>>()
    private val listeners = ArrayList<(List<Detection>) -> Unit>()

    fun register(m: VisionModule) = synchronized(this) { modules[m.id] = m }
    fun all(): List<VisionModule> = synchronized(this) { modules.values.toList() }
    fun isEnabled(id: String) = synchronized(this) { id in enabled }
    fun setEnabled(id: String, on: Boolean) {
        synchronized(this) {
            if (on) enabled.add(id) else { enabled.remove(id); modules[id]?.reset(); external.remove(id) }
        }
        if (!on) emit()
    }

    /** Listener is called on a background thread. */
    fun addListener(l: (List<Detection>) -> Unit) = synchronized(this) { listeners.add(l) }

    /** Called for every camera frame; frames are skipped while the previous one is processed. */
    fun submit(frame: Bitmap, ts: Long) {
        val active = synchronized(this) { modules.values.filter { it.id in enabled } }
        if (active.isEmpty()) { if (frameDetections.isNotEmpty()) { frameDetections = emptyList(); emit() }; return }
        if (!busy.compareAndSet(false, true)) return
        exec.execute {
            try {
                frameDetections = active.flatMap { m ->
                    try { m.process(frame, ts) } catch (_: Exception) { emptyList() }
                }
                emit()
            } finally {
                busy.set(false)
            }
        }
    }

    /** For detections produced elsewhere (e.g. the robot's own detector). Expire after 1.5 s. */
    fun publishExternal(id: String, dets: List<Detection>) {
        synchronized(this) {
            if (id !in enabled) return
            external[id] = System.currentTimeMillis() to dets
        }
        emit()
    }

    fun current(): List<Detection> {
        val now = System.currentTimeMillis()
        val ext = synchronized(this) { external.values.filter { now - it.first < 1500 }.flatMap { it.second } }
        return frameDetections + ext
    }

    private fun emit() {
        val d = current()
        val ls = synchronized(this) { listeners.toList() }
        ls.forEach { it(d) }
    }

    fun shutdown() = exec.shutdownNow()
}

/** Example module with no ML library: simple frame differencing on a 64x48 thumbnail. */
class MotionModule : VisionModule {
    override val id = "motion"
    override val title = "Motion"
    private var prev: IntArray? = null
    private val w = 64
    private val h = 48

    override fun reset() { prev = null }

    override fun process(frame: Bitmap, timestampMs: Long): List<Detection> {
        val small = Bitmap.createScaledBitmap(frame, w, h, true)
        val px = IntArray(w * h)
        small.getPixels(px, 0, w, 0, 0, w, h)
        if (small !== frame) small.recycle()
        val gray = IntArray(w * h) { val c = px[it]; ((c shr 16 and 0xff) * 3 + (c shr 8 and 0xff) * 6 + (c and 0xff)) / 10 }
        val p = prev
        prev = gray
        if (p == null) return emptyList()
        var minX = w; var minY = h; var maxX = -1; var maxY = -1; var count = 0
        for (y in 0 until h) for (x in 0 until w) {
            if (abs(gray[y * w + x] - p[y * w + x]) > 28) {
                count++
                if (x < minX) minX = x; if (x > maxX) maxX = x
                if (y < minY) minY = y; if (y > maxY) maxY = y
            }
        }
        // ignore noise and whole-frame changes (the robot itself moving / exposure jumps)
        if (count < 12 || count > w * h * 0.5) return emptyList()
        return listOf(
            Detection(
                "motion", count / (w * h).toFloat(),
                RectF(minX / w.toFloat(), minY / h.toFloat(), (maxX + 1) / w.toFloat(), (maxY + 1) / h.toFloat()),
                id, Color.parseColor("#F5A524")
            )
        )
    }
}

/** Draws detection boxes over an ImageView that uses FIT_CENTER. */
class DetectionOverlay(ctx: Context) : View(ctx) {
    @Volatile var detections: List<Detection> = emptyList()
    var imageW = 0
    var imageH = 0
    private val box = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = 4f }
    private val tagBg = Paint().apply { style = Paint.Style.FILL }
    private val text = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.parseColor("#08140F"); textSize = 28f; isFakeBoldText = true }

    init {
        importantForAccessibility = IMPORTANT_FOR_ACCESSIBILITY_NO
    }

    fun show(d: List<Detection>, w: Int, h: Int) {
        detections = d
        if (w > 0) { imageW = w; imageH = h }
        invalidate()
    }

    override fun onDraw(c: Canvas) {
        if (imageW <= 0 || imageH <= 0) return
        val s = minOf(width / imageW.toFloat(), height / imageH.toFloat())
        val dw = imageW * s
        val dh = imageH * s
        val ox = (width - dw) / 2
        val oy = (height - dh) / 2
        for (d in detections) {
            box.color = d.color
            tagBg.color = d.color
            val r = RectF(ox + d.box.left * dw, oy + d.box.top * dh, ox + d.box.right * dw, oy + d.box.bottom * dh)
            c.drawRect(r, box)
            val label = if (d.score in 0f..1f && d.label != "motion") "${d.label} ${(d.score * 100).toInt()}%" else d.label
            val tw = text.measureText(label) + 16
            c.drawRect(r.left, r.top - 36, r.left + tw, r.top, tagBg)
            c.drawText(label, r.left + 8, r.top - 9, text)
        }
    }
}
