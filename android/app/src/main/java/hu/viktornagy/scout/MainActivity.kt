package hu.viktornagy.scout

import android.app.Activity
import android.Manifest
import android.app.AlertDialog
import android.content.ClipData
import android.content.ClipboardManager
import android.content.Context
import android.content.SharedPreferences
import android.content.pm.ActivityInfo
import android.content.pm.PackageManager
import android.content.res.ColorStateList
import android.graphics.Bitmap
import android.graphics.BitmapFactory
import android.graphics.Color
import android.graphics.RectF
import android.graphics.Typeface
import android.graphics.drawable.GradientDrawable
import android.graphics.drawable.RippleDrawable
import android.os.Bundle
import android.os.Environment
import android.os.Handler
import android.os.Looper
import android.text.InputType
import android.view.Gravity
import android.view.MotionEvent
import android.view.View
import android.view.ViewGroup
import android.view.WindowManager
import android.widget.Button
import android.widget.EditText
import android.widget.FrameLayout
import android.widget.HorizontalScrollView
import android.widget.ImageView
import android.widget.LinearLayout
import android.widget.ScrollView
import android.widget.Switch
import android.widget.TextView
import android.widget.Toast
import hu.viktornagy.scout.vision.Detection
import hu.viktornagy.scout.vision.DetectionOverlay
import hu.viktornagy.scout.vision.MotionModule
import hu.viktornagy.scout.vision.RobotControl
import hu.viktornagy.scout.vision.VisionHub
import hu.viktornagy.scout.vision.VisionModule
import java.io.File
import java.net.Inet4Address
import java.net.NetworkInterface
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.concurrent.Executors
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicInteger
import kotlin.math.abs

class MainActivity : Activity() {
    // Palette (same as the design canvas)
    private val BG = Color.parseColor("#0E1013")
    private val RAIL = Color.parseColor("#121519")
    private val PANEL = Color.parseColor("#171A1F")
    private val LINE = Color.parseColor("#23272E")
    private val FIELD = Color.parseColor("#0A0C0F")
    private val CHIP = Color.parseColor("#1B1F25")
    private val BTN = Color.parseColor("#22262D")
    private val TX = Color.parseColor("#E9EBEF")
    private val MUTED = Color.parseColor("#9AA1AD")
    private val ACCENT = Color.parseColor("#F5A524")
    private val OK = Color.parseColor("#3ECF8E")
    private val OK_BG = Color.parseColor("#133227")
    private val BAD = Color.parseColor("#FF8A8A")
    private val BAD_BG = Color.parseColor("#3A1A1C")
    private val STOP = Color.parseColor("#E5484D")
    private val AMBER_BG = Color.parseColor("#2A2410")

    private val ports = listOf(22 to "SSH", 11311 to "ROS master", 9090 to "rosbridge", 80 to "HTTP", 8080 to "HTTP alt", 554 to "RTSP video")
    private val speeds = doubleArrayOf(0.08, 0.15, 0.30)
    private val speedNames = listOf("Slow", "Normal", "Fast")

    /** Subscribing to these makes the robot do something (Scout "DataPublisher" topics). */
    private val actionTopics = mapOf(
        "/CoreNode/backing_up" to "starts docking",
        "/MotorNode/disable" to "switches the motors off",
        "/MotorNode/disable_adjust" to "turns off heading correction",
        "/MotorNode/enable_fix_dir" to "changes the drive direction mode"
    )

    private val ui = Handler(Looper.getMainLooper())
    private val pool = Executors.newCachedThreadPool()
    private val generation = AtomicInteger(0)
    private lateinit var prefs: SharedPreferences

    @Volatile private var ros: Ros? = null
    @Volatile private var info: SystemInfo? = null
    @Volatile private var pub: TwistPublisher? = null
    @Volatile private var isResumedNow = false
    @Volatile private var lastJpeg: ByteArray? = null
    @Volatile private var frameW = 0
    @Volatile private var frameH = 0
    private var speedIdx = 1
    private var inspected: TopicInfo? = null
    private var portState = ports.map { "?" }.toMutableList()

    // wheel fault compensation
    private var yawTrim = 0.0   // rad/s added per 0.1 m/s of forward speed (+ = left)
    private var sideTrim = 0.0  // m/s sideways added per 0.1 m/s of forward speed
    private var assist = false  // gyro heading hold
    private var gyroSign = 0f   // +1/-1 once learned, 0 = unknown
    @Volatile private var gyroZ = 0.0
    @Volatile private var yawRaw = 0.0
    private var holdActive = false
    private var holdTarget = 0.0
    private var calibAcc = 0.0
    private var calibN = 0

    // vision
    private val vision = VisionHub()

    // follow / tof / voice
    private val STOP_DIST = 0.22f
    private var followOn = false
    private var followTarget = "person"
    @Volatile private var tgtCx = 0f
    @Volatile private var tgtH = 0f
    @Volatile private var tgtStamp = 0L
    @Volatile private var tofM = Float.NaN
    @Volatile private var tofGated = false
    private lateinit var followBtn: Button
    private lateinit var voiceBtn: Button
    private var voice: VoiceController? = null
    private val AUDIO_REQ = 77
    private val followHandler = Handler(Looper.getMainLooper())
    private val logBuf = java.util.ArrayDeque<String>()
    private var logView: TextView? = null
    private val logHandler = Handler(Looper.getMainLooper())
    private var followLogAt = 0L
    private val logFmt = SimpleDateFormat("HH:mm:ss.SSS", Locale.US)
    @Volatile private var lookOn = false
    private var smCx = 0f
    private var smH = 0f
    private var followSize = 0.60f  // desired person box height (bigger = closer); ToF points at the floor so box size is the reliable distance cue
    @Volatile private var smTof = Float.NaN
    private var lastSeenSide = 1f
    @Volatile private var comeOn = false
    private var comeStart = 0L
    private var arrivedCount = 0
    private lateinit var comeBtn: Button
    private lateinit var listenBtn: Button
    private var listener: AudioListener? = null
    private lateinit var lookBtn: Button

    // layout mode
    private val phone by lazy { resources.configuration.smallestScreenWidthDp < 600 }
    private val landscape by lazy { resources.configuration.screenWidthDp > resources.configuration.screenHeightDp }
    private val compact by lazy { phone && landscape }

    // Views
    private lateinit var driveView: View
    private lateinit var diagView: View
    private lateinit var navDrive: Button
    private lateinit var navDiag: Button
    private lateinit var ipLabel: TextView
    private lateinit var statusChip: TextView
    private lateinit var batteryChip: TextView
    private lateinit var latencyChip: TextView
    private lateinit var activityChip: TextView
    private lateinit var cameraImage: ImageView
    private lateinit var cameraLabel: TextView
    private lateinit var overlay: DetectionOverlay
    private val visionButtons = HashMap<String, Button>()
    private var telLin: TextView? = null
    private var telTurn: TextView? = null
    private var telOut: TextView? = null
    private var telSafety: TextView? = null
    private var driveMode = 0  // 0 = 6-way dual, 1 = classic, 2 = nudge buttons
    private var stickSize = 180
    private var classicStick: Joystick? = null
    private var moveStick: Joystick? = null
    private var turnStick: Joystick? = null
    private var moveFwd = 0.0
    private var moveSide = 0.0
    private var turnCmd = 0.0
    private lateinit var driveControls: FrameLayout
    private val modeSelButtons = ArrayList<Button>()
    private var holdRunnable: Runnable? = null
    private val speedButtons = ArrayList<Button>()
    private lateinit var nightBtn: Button
    private lateinit var dockBtn: Button
    private lateinit var wheelBtn: Button
    private var nightOn = false
    @Volatile private var dockSub: Subscription? = null
    private lateinit var ipEdit: EditText
    private lateinit var diagStatus: TextView
    private val portCells = ArrayList<TextView>()
    private lateinit var masterLine: TextView
    private lateinit var topicList: LinearLayout
    private lateinit var inspName: TextView
    private lateinit var inspMeta: TextView
    private lateinit var inspValue: TextView
    private lateinit var inspImage: ImageView
    private lateinit var inspHex: TextView
    private lateinit var ssidEdit: EditText
    private lateinit var wifiPassEdit: EditText
    private var diagScroll: ScrollView? = null
    private var diagPreview: ImageView? = null
    private var diagOverlay: DetectionOverlay? = null
    private var detText: TextView? = null
    private var detRate: TextView? = null
    private var showBoxes = true
    @Volatile private var imuLive = false
    private val imuRunning = java.util.concurrent.atomic.AtomicBoolean(false)
    private lateinit var shellOut: TextView
    private lateinit var shellCmd: EditText
    private lateinit var shellPass: EditText
    private lateinit var shellUser: EditText
    private var inspPanel: View? = null

    /** What AI behaviours drive through. Applies the wheel-fault compensation. */
    val robotControl = object : RobotControl {
        override fun drive(forward: Double, turn: Double, side: Double) {
            val (f, t, s) = compensate(forward, turn, side, userTurning = abs(turn) > 0.05)
            pub?.drive(f, t, s)
        }
        override fun stop() { pub?.stop() }
        override fun isConnected() = ros != null
    }

    // ------------------------------------------------------------------ lifecycle
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        prefs = getSharedPreferences("scout", Context.MODE_PRIVATE)
        yawTrim = prefs.getFloat("yawTrim", 0f).toDouble()
        sideTrim = prefs.getFloat("sideTrim", 0f).toDouble()
        assist = prefs.getBoolean("assist", false)
        gyroSign = prefs.getFloat("gyroSign", 0f)
        showBoxes = prefs.getBoolean("showBoxes", true)
        followSize = prefs.getFloat("followSize", 0.60f)
        driveMode = prefs.getInt("driveMode", 0)
        requestedOrientation = if (phone) ActivityInfo.SCREEN_ORIENTATION_FULL_USER else ActivityInfo.SCREEN_ORIENTATION_SENSOR_LANDSCAPE
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        window.statusBarColor = BG
        window.navigationBarColor = BG
        setupVision()
        setContentView(buildRoot())
        pool.execute {
            try {
                pub = TwistPublisher { msg -> ui.post { telOut?.text = msg } }
            } catch (e: Exception) {
                ui.post { toast("Drive publisher failed: ${e.message}") }
            }
        }
        val ip = prefs.getString("ip", "") ?: ""
        if (ip.isNotEmpty()) {
            showDrive(true)
            runTest(ip, quiet = true)
        } else {
            showDrive(false)
        }
    }

    override fun onResume() {
        super.onResume()
        isResumedNow = true
        startLoops()
        logHandler.post(logTicker)
    }

    override fun onPause() {
        super.onPause()
        isResumedNow = false
        logHandler.removeCallbacks(logTicker)
        generation.incrementAndGet()
        releaseSticks()
        pub?.stop()
        cancelDock()
        if (followOn) setFollow(false)
        if (lookOn) { lookOn = false }
        if (comeOn) { comeOn = false; followHandler.removeCallbacks(comeRunnable) }
        listener?.stop(); listener = null
        voice?.stop()
    }

    override fun onDestroy() {
        super.onDestroy()
        val p = pub
        pool.execute { p?.shutdown() }
        pool.shutdown()
        vision.shutdown()
        voice?.stop()
    }

    // ------------------------------------------------------------------ vision setup
    private fun setupVision() {
        // The robot's own on-board detector (/CoreNode/obj): results arrive via objLoop.
        vision.register(object : VisionModule {
            override val id = "robot_ai"
            override val title = "Robot AI"
            override fun process(frame: Bitmap, timestampMs: Long): List<Detection> = emptyList()
        })
        // Example tablet-side module. Add TFLite / ML Kit modules here.
        vision.register(MotionModule())
        vision.addListener { dets ->
            ui.post {
                if (::overlay.isInitialized) overlay.show(if (showBoxes) dets else emptyList(), frameW, frameH)
                diagOverlay?.show(if (showBoxes) dets else emptyList(), frameW, frameH)
                val robot = dets.filter { it.source == "robot_ai" }
                val tgt = robot.filter { it.label == "person" || it.label == "cat" || it.label == "dog" }.maxByOrNull { it.score }
                if (tgt != null) {
                    tgtCx = (tgt.box.left + tgt.box.right) / 2f
                    tgtH = tgt.box.bottom - tgt.box.top
                    tgtStamp = System.currentTimeMillis()
                    followTarget = tgt.label
                }
                detText?.text = when {
                    !vision.isEnabled("robot_ai") -> "Onboard detection is off"
                    robot.isEmpty() -> "Nothing detected"
                    else -> robot.joinToString("\n") { String.format(Locale.US, "%s  %.0f %%   box %.2f,%.2f – %.2f,%.2f", it.label, it.score * 100, it.box.left, it.box.top, it.box.right, it.box.bottom) }
                }
            }
        }
        // Future AI behaviours: vision.addListener { dets -> ...; robotControl.drive(...) }
    }

    // ------------------------------------------------------------------ helpers
    private fun dp(v: Int) = (v * resources.displayMetrics.density).toInt()

    private fun rounded(color: Int, radius: Int, stroke: Int? = null) = GradientDrawable().apply {
        setColor(color)
        cornerRadius = dp(radius).toFloat()
        if (stroke != null) setStroke(dp(1), stroke)
    }

    private fun tv(text: String, sp: Float, color: Int = TX, bold: Boolean = false, mono: Boolean = false) =
        TextView(this).apply {
            this.text = text
            textSize = sp
            setTextColor(color)
            typeface = Typeface.create(if (mono) Typeface.MONOSPACE else Typeface.SANS_SERIF, if (bold) Typeface.BOLD else Typeface.NORMAL)
        }

    private fun btn(text: String, bg: Int, fg: Int, sp: Float = 14f, onClick: () -> Unit) = Button(this).apply {
        this.text = text
        isAllCaps = false
        textSize = sp
        setTextColor(fg)
        typeface = Typeface.create(Typeface.SANS_SERIF, Typeface.BOLD)
        background = RippleDrawable(ColorStateList.valueOf(0x33FFFFFF), rounded(bg, 12), null)
        stateListAnimator = null
        minHeight = dp(40)
        minimumHeight = dp(40)
        minWidth = 0
        minimumWidth = 0
        setPadding(dp(10), 0, dp(10), 0)
        setOnClickListener { onClick() }
    }

    private fun lp(w: Int, h: Int, weight: Float = 0f) = LinearLayout.LayoutParams(w, h, weight)
    private val MATCH = ViewGroup.LayoutParams.MATCH_PARENT
    private val WRAP = ViewGroup.LayoutParams.WRAP_CONTENT

    private fun row(gapDp: Int = 0) = LinearLayout(this).apply {
        orientation = LinearLayout.HORIZONTAL
        gravity = Gravity.CENTER_VERTICAL
        if (gapDp > 0) {
            showDividers = LinearLayout.SHOW_DIVIDER_MIDDLE
            dividerDrawable = GradientDrawable().apply { setSize(dp(gapDp), dp(gapDp)); setColor(Color.TRANSPARENT) }
        }
    }

    private fun col(gapDp: Int = 0) = row(gapDp).apply { orientation = LinearLayout.VERTICAL; gravity = Gravity.NO_GRAVITY }

    private fun chip(text: String, bg: Int = CHIP, fg: Int = TX) = tv(text, 13f, fg, bold = true).apply {
        background = rounded(bg, 99)
        setPadding(dp(12), dp(6), dp(12), dp(6))
        maxLines = 1
    }

    private fun divider() = View(this).apply { setBackgroundColor(LINE) }

    private fun toast(s: String) = Toast.makeText(this, s, Toast.LENGTH_SHORT).show()

    private fun alive(g: Int) = isResumedNow && generation.get() == g

    private fun f2(v: Double) = String.format(Locale.US, "%.2f", v)

    fun logln(m: String) {
        val line = logFmt.format(Date()) + "  " + m
        synchronized(logBuf) { logBuf.addLast(line); while (logBuf.size > 400) logBuf.removeFirst() }
    }

    private val logTicker = object : Runnable {
        override fun run() {
            if (!isResumedNow) return
            if (diagView.visibility == View.VISIBLE) logView?.let { v ->
                val txt = synchronized(logBuf) { logBuf.toList().takeLast(50).joinToString("\n") }
                if (v.text.toString() != txt) v.text = txt
            }
            logHandler.postDelayed(this, 600)
        }
    }

    // ------------------------------------------------------------------ layout
    private fun buildRoot(): View {
        val content = FrameLayout(this)
        driveView = buildDrive()
        diagView = buildDiag()
        content.addView(driveView, FrameLayout.LayoutParams(MATCH, MATCH))
        content.addView(diagView, FrameLayout.LayoutParams(MATCH, MATCH))

        if (!landscape) {
            val root = col().apply { setBackgroundColor(BG) }
            root.addView(content, lp(MATCH, 0, 1f))
            root.addView(divider(), lp(MATCH, dp(1)))
            val bar = row(8).apply {
                setBackgroundColor(RAIL)
                setPadding(dp(12), dp(8), dp(12), dp(8))
            }
            navDrive = btn("Drive", RAIL, MUTED, 15f) { showDrive(true) }
            navDiag = btn("Diagnose", RAIL, MUTED, 15f) { showDrive(false) }
            bar.addView(navDrive, lp(0, dp(52), 1f))
            bar.addView(navDiag, lp(0, dp(52), 1f))
            root.addView(bar, lp(MATCH, WRAP))
            return root
        }

        val railW = if (compact) 76 else 92
        val root = row().apply { setBackgroundColor(BG); gravity = Gravity.NO_GRAVITY }
        val rail = col(8).apply {
            setBackgroundColor(RAIL)
            gravity = Gravity.CENTER_HORIZONTAL
            setPadding(0, dp(if (compact) 10 else 20), 0, dp(10))
        }
        rail.addView(tv("S", 18f, RAIL, bold = true).apply {
            gravity = Gravity.CENTER
            background = rounded(ACCENT, 12)
        }, lp(dp(40), dp(40)).apply { bottomMargin = dp(if (compact) 6 else 18) })
        navDrive = btn("Drive", RAIL, MUTED, 12f) { showDrive(true) }
        navDiag = btn("Diagnose", RAIL, MUTED, 12f) { showDrive(false) }
        rail.addView(navDrive, lp(dp(railW - 12), dp(56)))
        rail.addView(navDiag, lp(dp(railW - 12), dp(56)))
        root.addView(rail, lp(dp(railW), MATCH))
        root.addView(divider(), lp(dp(1), MATCH))
        root.addView(content, lp(0, MATCH, 1f))
        return root
    }

    private fun showDrive(drive: Boolean) {
        driveView.visibility = if (drive) View.VISIBLE else View.GONE
        diagView.visibility = if (drive) View.GONE else View.VISIBLE
        navDrive.background = rounded(if (drive) BTN else RAIL, 14)
        navDrive.setTextColor(if (drive) ACCENT else MUTED)
        navDiag.background = rounded(if (!drive) BTN else RAIL, 14)
        navDiag.setTextColor(if (!drive) ACCENT else MUTED)
        if (!drive) releaseSticks()
    }

    private fun buildCamera(): FrameLayout {
        val cam = FrameLayout(this).apply {
            background = rounded(Color.parseColor("#07090B"), 18, LINE)
            clipToOutline = true
        }
        cameraImage = ImageView(this).apply {
            scaleType = ImageView.ScaleType.FIT_CENTER
            contentDescription = "Robot camera"
        }
        cam.addView(cameraImage, FrameLayout.LayoutParams(MATCH, MATCH))
        overlay = DetectionOverlay(this)
        cam.addView(overlay, FrameLayout.LayoutParams(MATCH, MATCH))
        cameraLabel = tv("Camera: connecting…", 12f, Color.parseColor("#C9CED6"), mono = true).apply {
            background = rounded(Color.parseColor("#B3000000"), 8)
            setPadding(dp(10), dp(5), dp(10), dp(5))
            maxLines = 2
        }
        cam.addView(cameraLabel, FrameLayout.LayoutParams(WRAP, WRAP).apply { setMargins(dp(10), dp(10), dp(10), 0) })
        val vrow = row(6)
        visionButtons.clear()
        for (m in vision.all()) {
            val b = btn(m.title, Color.parseColor("#B3000000"), TX, 12f) { toggleVision(m.id) }
            visionButtons[m.id] = b
            vrow.addView(b, lp(WRAP, dp(36)))
        }
        paintVision()
        cam.addView(vrow, FrameLayout.LayoutParams(WRAP, WRAP, Gravity.BOTTOM or Gravity.START).apply { setMargins(dp(10), 0, 0, dp(10)) })
        return cam
    }

    private fun buildDrive(): View {
        val pad = if (phone) 12 else 22
        val v = col(if (compact) 8 else 12).apply { setPadding(dp(pad), dp(if (phone) 10 else 18), dp(pad), dp(if (phone) 10 else 20)) }

        // header: title + chips (scroll sideways if the screen is narrow)
        statusChip = chip("Not connected", BAD_BG, BAD)
        batteryChip = chip("Battery –")
        latencyChip = chip("– ms").apply { typeface = Typeface.MONOSPACE }
        activityChip = chip("", AMBER_BG, ACCENT).apply { visibility = View.GONE }
        val header = row(10)
        val titles = col()
        titles.addView(tv("Scout", if (compact) 16f else 20f, bold = true))
        ipLabel = tv("not connected", 11f, MUTED, mono = true)
        titles.addView(ipLabel)
        header.addView(titles)
        val chips = row(8)
        chips.addView(activityChip)
        chips.addView(statusChip)
        chips.addView(batteryChip)
        chips.addView(latencyChip)
        header.addView(HorizontalScrollView(this).apply { isHorizontalScrollBarEnabled = false; addView(chips) }, lp(0, WRAP, 1f))
        v.addView(header, lp(MATCH, WRAP))

        val cam = buildCamera()

        // telemetry
        fun cell(parent: LinearLayout, label: String, value: String): TextView {
            val c = col(2).apply {
                background = rounded(PANEL, 14, LINE)
                setPadding(dp(12), dp(8), dp(12), dp(8))
            }
            c.addView(tv(label, 11f, MUTED, bold = true))
            val t = tv(value, if (phone) 14f else 17f, bold = true, mono = true).apply { maxLines = 1 }
            c.addView(t)
            parent.addView(c, lp(0, WRAP, 1f))
            return t
        }
        val teleA = row(8)
        val teleB = if (phone && !landscape) row(8) else teleA
        telLin = cell(teleA, "FORWARD m/s", "0.00")
        telTurn = cell(teleA, "TURN rad/s", "0.00")
        telOut = cell(teleB, "OUTPUT", "–")
        telSafety = cell(teleB, "SAFETY", "Dead-man 0.4 s").apply { setTextColor(OK) }

        // joystick card
        val card = col(if (compact) 8 else 12).apply {
            background = rounded(PANEL, 18, LINE)
            setPadding(dp(14), dp(12), dp(14), dp(12))
            gravity = Gravity.CENTER_HORIZONTAL
        }
        if (!compact) {
            val lab = row()
            lab.addView(tv("DRIVE", 12f, MUTED, bold = true), lp(0, WRAP, 1f))
            lab.addView(tv("hold to move", 12f, TX, mono = true))
            card.addView(lab, lp(MATCH, WRAP))
        }
        val js = when {
            compact -> minOf(170, resources.configuration.screenHeightDp - 150)
            phone -> minOf(250, resources.configuration.screenWidthDp - 90)
            else -> 200
        }
        stickSize = js
        val modeSel = row(4).apply { background = rounded(BG, 12); setPadding(dp(4), dp(4), dp(4), dp(4)) }
        modeSelButtons.clear()
        listOf("6-way", "Classic", "Nudge").forEachIndexed { i, n ->
            val b = btn(n, BG, TX, 12f) { driveMode = i; prefs.edit().putInt("driveMode", i).apply(); paintModeSel(); renderDriveControls() }
            modeSelButtons.add(b)
            modeSel.addView(b, lp(0, dp(34), 1f))
        }
        card.addView(modeSel, lp(MATCH, WRAP))
        driveControls = FrameLayout(this)
        card.addView(driveControls, lp(MATCH, WRAP))
        paintModeSel(); renderDriveControls()
        val seg = row(4).apply {
            background = rounded(BG, 12)
            setPadding(dp(4), dp(4), dp(4), dp(4))
        }
        speedButtons.clear()
        speedNames.forEachIndexed { i, n ->
            val b = btn(n, BG, TX, 13f) { speedIdx = i; paintSpeeds() }
            speedButtons.add(b)
            seg.addView(b, lp(0, dp(40), 1f))
        }
        paintSpeeds()
        card.addView(seg, lp(MATCH, WRAP))

        val photoBtn = btn("Photo", PANEL, TX) { savePhoto() }
        nightBtn = btn("Night IR", PANEL, TX) { toggleNight() }
        dockBtn = btn("Dock", PANEL, TX) { toggleDock() }
        wheelBtn = btn("Wheel fix", PANEL, TX) { showWheelDialog() }
        paintWheelBtn()
        val stopBtn = btn("STOP", STOP, Color.WHITE, 20f) { stopAll() }
        followBtn = btn("Follow", PANEL, TX) { setFollow(!followOn) }
        followBtn.setOnLongClickListener { showFollowSettings(); true }
        comeBtn = btn("Come to me", PANEL, TX) { setCome(!comeOn) }
        voiceBtn = btn("Voice", PANEL, TX) { toggleVoice() }
        lookBtn = btn("Look around", PANEL, TX) { setLook(!lookOn) }
        listenBtn = btn("Listen", PANEL, TX) { toggleListen() }
        paintFollowBtn(); paintVoiceBtn(); paintLookBtn(); paintComeBtn(); paintListenBtn()

        fun bar(btns: List<Button>, hdp: Int): HorizontalScrollView {
            val r = row(8)
            btns.forEach { r.addView(it, lp(dp(106), dp(hdp))) }
            return HorizontalScrollView(this).apply { isHorizontalScrollBarEnabled = false; addView(r) }
        }
        val modeBtns = listOf(followBtn, comeBtn, lookBtn, voiceBtn)
        val toolBtns = listOf(photoBtn, nightBtn, dockBtn, wheelBtn, listenBtn)

        when {
            compact -> {
                val body = row(10).apply { gravity = Gravity.NO_GRAVITY }
                val left = col(8)
                left.addView(cam, lp(MATCH, 0, 1f))
                left.addView(bar(modeBtns, 44), lp(MATCH, WRAP))
                left.addView(bar(toolBtns, 44), lp(MATCH, WRAP))
                body.addView(left, lp(0, MATCH, 1f))
                val rc = col(8)
                rc.addView(ScrollView(this).apply { isFillViewport = true; addView(card) }, lp(MATCH, 0, 1f))
                rc.addView(stopBtn, lp(MATCH, dp(52)))
                body.addView(rc, lp(dp(js + 40), MATCH))
                v.addView(body, lp(MATCH, 0, 1f))
                return v
            }
            phone -> {
                val camH = ((resources.configuration.screenWidthDp - 2 * pad) * 9) / 16
                v.addView(cam, lp(MATCH, dp(camH)))
                v.addView(teleA, lp(MATCH, WRAP))
                v.addView(teleB, lp(MATCH, WRAP))
                v.addView(card, lp(MATCH, WRAP))
                v.addView(bar(modeBtns, 50), lp(MATCH, WRAP))
                v.addView(bar(toolBtns, 50), lp(MATCH, WRAP))
                v.addView(stopBtn, lp(MATCH, dp(64)))
                return ScrollView(this).apply { isFillViewport = true; addView(v) }
            }
            else -> {
                val body = row(16).apply { gravity = Gravity.NO_GRAVITY }
                val left = col(12)
                left.addView(cam, lp(MATCH, 0, 1f))
                left.addView(teleA, lp(MATCH, WRAP))
                body.addView(left, lp(0, MATCH, 1f))
                val right = col(12)
                right.addView(card, lp(MATCH, WRAP))
                right.addView(bar(modeBtns, 56), lp(MATCH, WRAP))
                right.addView(bar(toolBtns, 56), lp(MATCH, WRAP))
                right.addView(View(this), lp(MATCH, 0, 1f))
                right.addView(stopBtn, lp(MATCH, dp(76)))
                val rs = ScrollView(this).apply { isFillViewport = true; isVerticalScrollBarEnabled = false }
                rs.addView(right, FrameLayout.LayoutParams(MATCH, WRAP))
                body.addView(rs, lp(dp(300), MATCH))
                v.addView(body, lp(MATCH, 0, 1f))
                return v
            }
        }
    }

    private fun cancelAutoModes() {
        if (followOn) setFollow(false)
        if (lookOn) setLook(false)
        if (comeOn) setCome(false)
    }

    private fun releaseSticks() {
        classicStick?.release(); moveStick?.release(); turnStick?.release(); stopHoldInternal()
    }

    private fun paintModeSel() {
        modeSelButtons.forEachIndexed { i, b ->
            val on = i == driveMode
            b.background = rounded(if (on) ACCENT else BG, 9)
            b.setTextColor(if (on) RAIL else Color.parseColor("#C9CED6"))
        }
    }

    private fun renderDriveControls() {
        if (!::driveControls.isInitialized) return
        releaseSticks()
        driveControls.removeAllViews()
        classicStick = null; moveStick = null; turnStick = null
        when (driveMode) {
            1 -> {
                val st = Joystick(this, { x, y -> onJoystick(x, y) }, { onJoystickRelease() })
                classicStick = st
                driveControls.addView(st, FrameLayout.LayoutParams(dp(stickSize), dp(stickSize), Gravity.CENTER))
            }
            2 -> driveControls.addView(buildNudgePad(), FrameLayout.LayoutParams(MATCH, WRAP))
            else -> {
                val h = minOf(stickSize, 160)
                val rowc = row(12)
                val mv = Joystick(this, { x, y -> onMoveStick(x, y) }, { onMoveStickRelease() })
                val tn = Joystick(this, { x, y -> onTurnStick(x, y) }, { onTurnStickRelease() })
                moveStick = mv; turnStick = tn
                val lc = col(4); lc.addView(mv, lp(MATCH, dp(h))); lc.addView(tv("move", 11f, MUTED).apply { gravity = Gravity.CENTER_HORIZONTAL }, lp(MATCH, WRAP))
                val rc = col(4); rc.addView(tn, lp(MATCH, dp(h))); rc.addView(tv("turn", 11f, MUTED).apply { gravity = Gravity.CENTER_HORIZONTAL }, lp(MATCH, WRAP))
                rowc.addView(lc, lp(0, WRAP, 1f)); rowc.addView(rc, lp(0, WRAP, 1f))
                driveControls.addView(rowc, FrameLayout.LayoutParams(MATCH, WRAP))
            }
        }
    }

    private fun buildNudgePad(): View {
        val pad = col(8).apply { setPadding(0, dp(6), 0, dp(6)) }
        fun cell(label: String, fdir: Int, sdir: Int, tdir: Int): View {
            val b = btn(label, PANEL, TX, 20f) {}
            b.setOnTouchListener { _, e ->
                when (e.actionMasked) {
                    MotionEvent.ACTION_DOWN -> { cancelAutoModes(); startHold(fdir, sdir, tdir); true }
                    MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> { stopHold(); true }
                    else -> false
                }
            }
            return b
        }
        fun blank(): View = View(this)
        val rows = listOf(
            listOf(cell("↶", 0, 0, 1), cell("↑", 1, 0, 0), cell("↷", 0, 0, -1)),
            listOf(cell("←", 0, -1, 0), blank(), cell("→", 0, 1, 0)),
            listOf(blank(), cell("↓", -1, 0, 0), blank())
        )
        rows.forEach { r ->
            val rr = row(8)
            r.forEach { rr.addView(it, lp(0, dp(54), 1f)) }
            pad.addView(rr, lp(MATCH, WRAP))
        }
        return pad
    }

    private fun startHold(fdir: Int, sdir: Int, tdir: Int) {
        stopHoldInternal()
        val r = object : Runnable {
            override fun run() {
                val sp = speeds[speedIdx]
                val t = (tdir * sp * 3).coerceIn(-0.6, 0.6)
                robotControl.drive(fdir * sp, t, sdir * sp)
                telLin?.text = f2(fdir * sp); telTurn?.text = f2(t)
                ui.postDelayed(this, 150)
            }
        }
        holdRunnable = r; ui.post(r)
    }

    private fun stopHold() { stopHoldInternal(); pub?.stop(); telLin?.text = "0.00"; telTurn?.text = "0.00" }
    private fun stopHoldInternal() { holdRunnable?.let { ui.removeCallbacks(it) }; holdRunnable = null }

    private fun onMoveStick(x: Float, y: Float) {
        cancelAutoModes(); val sp = speeds[speedIdx]
        moveFwd = (y * sp).toDouble(); moveSide = (x * sp).toDouble(); sendDual()
    }
    private fun onMoveStickRelease() { moveFwd = 0.0; moveSide = 0.0; sendDual() }
    private fun onTurnStick(x: Float, y: Float) {
        cancelAutoModes(); val sp = speeds[speedIdx]
        turnCmd = (-x * sp * 4).toDouble().coerceIn(-0.6, 0.6); sendDual()
    }
    private fun onTurnStickRelease() { turnCmd = 0.0; sendDual() }
    private fun sendDual() {
        if (abs(moveFwd) < 0.001 && abs(moveSide) < 0.001 && abs(turnCmd) < 0.001) {
            pub?.stop(); telLin?.text = "0.00"; telTurn?.text = "0.00"
        } else {
            robotControl.drive(moveFwd, turnCmd, moveSide)
            telLin?.text = f2(moveFwd); telTurn?.text = f2(turnCmd)
            telSafety?.apply { if (!tofGated) { text = "Driving"; setTextColor(OK) } }
        }
    }

    private fun paintSpeeds() {
        speedButtons.forEachIndexed { i, b ->
            val on = i == speedIdx
            b.background = rounded(if (on) ACCENT else BG, 9)
            b.setTextColor(if (on) RAIL else Color.parseColor("#C9CED6"))
        }
    }

    private fun paintVision() {
        visionButtons.forEach { (id, b) ->
            val on = vision.isEnabled(id)
            b.background = rounded(if (on) ACCENT else Color.parseColor("#B3000000"), 10)
            b.setTextColor(if (on) RAIL else TX)
        }
    }

    private fun toggleVision(id: String) {
        val on = !vision.isEnabled(id)
        if (id == "robot_ai") setRobotAi(on) else vision.setEnabled(id, on)
        paintVision()
    }

    /**
     * The robot only PUBLISHES a detection on /CoreNode/obj when that class is enabled in its
     * monitor setting (person/cat/dog). Turning the app toggle on tells the robot to enable them.
     */
    private fun setRobotAi(on: Boolean) {
        vision.setEnabled("robot_ai", on)
        val r = ros ?: return
        val json = if (on)
            "{\"person\":true,\"cat\":true,\"dog\":true,\"motion\":false,\"zone\":{\"active\":false,\"motion\":false,\"areas\":[]}}"
        else
            "{\"person\":false,\"cat\":false,\"dog\":false,\"motion\":false,\"zone\":{\"active\":false,\"motion\":false,\"areas\":[]}}"
        pool.execute {
            try {
                r.callService("/UtilNode/ai_set_detect_setting", Decode.rosString(json))
                if (on) ui.post { toast("Onboard detection enabled on the robot") }
            } catch (e: Exception) {
                ui.post { toast("Could not set detection: ${e.message}") }
            }
        }
    }

    private fun paintWheelBtn() {
        val active = assist || yawTrim != 0.0 || sideTrim != 0.0
        wheelBtn.background = rounded(if (active) AMBER_BG else PANEL, 12)
        wheelBtn.setTextColor(if (active) ACCENT else TX)
    }

    private fun buildDiag(): View {
        val wide = !phone
        val pad = if (phone) 12 else 22
        val v = col(12).apply { setPadding(dp(pad), dp(if (phone) 10 else 18), dp(pad), dp(if (phone) 14 else 20)) }

        val titles = col()
        titles.addView(tv("Diagnostics", 20f, bold = true))
        titles.addView(tv("Checks the robot directly over Wi-Fi: no account, no cloud", 12f, MUTED))
        ipEdit = EditText(this).apply {
            setText(prefs.getString("ip", "") ?: "")
            hint = "Robot IP, e.g. 10.42.0.1"
            setHintTextColor(MUTED)
            setTextColor(TX)
            textSize = 15f
            typeface = Typeface.MONOSPACE
            inputType = InputType.TYPE_CLASS_TEXT or InputType.TYPE_TEXT_VARIATION_URI
            isSingleLine = true
            background = rounded(FIELD, 12, Color.parseColor("#2C313A"))
            setPadding(dp(12), 0, dp(12), 0)
        }
        val scanBtn = btn("Scan network", CHIP, TX) { scan() }
        val runBtn = btn("Run test", ACCENT, RAIL) {
            val ip = ipEdit.text.toString().trim()
            if (ip.isEmpty()) toast("Enter the robot IP or tap Scan network") else runTest(ip, quiet = false)
        }
        if (wide) {
            val header = row(12)
            header.addView(titles, lp(0, WRAP, 1f))
            header.addView(tv("Robot IP", 13f, MUTED))
            header.addView(ipEdit, lp(dp(180), dp(44)))
            header.addView(scanBtn, lp(WRAP, dp(44)))
            header.addView(runBtn, lp(WRAP, dp(44)))
            v.addView(header, lp(MATCH, WRAP))
        } else {
            v.addView(titles, lp(MATCH, WRAP))
            val r1 = row(8)
            r1.addView(ipEdit, lp(0, dp(48), 1f))
            r1.addView(runBtn, lp(WRAP, dp(48)))
            r1.addView(scanBtn, lp(WRAP, dp(48)))
            v.addView(r1, lp(MATCH, WRAP))
        }

        diagStatus = tv("Enter the robot's IP (see your router's device list) or tap Scan network.", 13f, MUTED)
        v.addView(diagStatus, lp(MATCH, WRAP))

        val perRow = if (phone && !landscape) 3 else 6
        val prows = (0 until ports.size / perRow).map { row(8) }
        portCells.clear()
        ports.forEachIndexed { i, (p, n) ->
            val c = tv("$p\n$n", if (phone) 12f else 13f, TX, mono = true).apply {
                background = rounded(PANEL, 14, LINE)
                setPadding(dp(10), dp(8), dp(10), dp(8))
            }
            portCells.add(c)
            prows[i / perRow].addView(c, lp(0, WRAP, 1f))
        }
        prows.forEach { v.addView(it, lp(MATCH, WRAP)) }

        // topics
        val topics = col(8).apply {
            background = rounded(PANEL, 18, LINE)
            setPadding(dp(if (phone) 12 else 16), dp(14), dp(if (phone) 12 else 16), dp(14))
        }
        masterLine = tv("ROS MASTER  ·  not tested", 12f, MUTED, bold = true)
        topics.addView(masterLine)
        val hdr = row(8)
        hdr.addView(tv("TOPIC  /  TYPE", 11f, MUTED, bold = true), lp(0, WRAP, 1f))
        hdr.addView(tv("PUB/SUB", 11f, MUTED, bold = true), lp(dp(if (phone) 56 else 70), WRAP))
        hdr.addView(View(this), lp(dp(if (phone) 72 else 84), 1))
        topics.addView(hdr, lp(MATCH, WRAP))
        topicList = col()
        if (wide) topics.addView(ScrollView(this).apply { addView(topicList) }, lp(MATCH, 0, 1f))
        else topics.addView(topicList, lp(MATCH, WRAP))

        // inspector
        val insp = col(10).apply {
            background = rounded(PANEL, 18, LINE)
            setPadding(dp(16), dp(14), dp(16), dp(14))
        }
        inspPanel = insp
        insp.addView(tv("INSPECTOR", 12f, MUTED, bold = true))
        inspName = tv("Tap Grab on a topic", 15f, ACCENT, bold = true, mono = true)
        inspMeta = tv("", 12f, MUTED, mono = true)
        insp.addView(inspName)
        insp.addView(inspMeta)
        val valueBox = col(4).apply { background = rounded(FIELD, 12); setPadding(dp(12), dp(12), dp(12), dp(12)) }
        valueBox.addView(tv("VALUE", 11f, MUTED, bold = true))
        inspValue = tv("–", 18f, bold = true, mono = true)
        valueBox.addView(inspValue)
        insp.addView(valueBox, lp(MATCH, WRAP))
        inspImage = ImageView(this).apply {
            scaleType = ImageView.ScaleType.FIT_CENTER
            visibility = View.GONE
            contentDescription = "Picture from the topic"
        }
        insp.addView(inspImage, lp(MATCH, dp(160)))
        val hexBox = col(4).apply { background = rounded(FIELD, 12); setPadding(dp(12), dp(12), dp(12), dp(12)) }
        hexBox.addView(tv("RAW (HEX)", 11f, MUTED, bold = true))
        inspHex = tv("", 12f, Color.parseColor("#C9CED6"), mono = true)
        hexBox.addView(inspHex)
        insp.addView(hexBox, lp(MATCH, WRAP))
        val b = row(8)
        b.addView(btn("Grab again", BTN, TX) { inspected?.let { grab(it) } }, lp(0, dp(44), 1f))
        b.addView(btn("Copy report", BTN, TX) { copyReport() }, lp(0, dp(44), 1f))
        insp.addView(b, lp(MATCH, WRAP))

        if (!wide) {
            v.addView(insp, lp(MATCH, WRAP))
            v.addView(topics, lp(MATCH, WRAP))
            val tools = col(10).apply {
                background = rounded(PANEL, 18, LINE)
                setPadding(dp(16), dp(6), dp(16), dp(14))
            }
            buildTools(tools)
            v.addView(tools, lp(MATCH, WRAP))
            val sc = ScrollView(this).apply { addView(v) }
            diagScroll = sc
            return sc
        }

        buildTools(insp)
        val body = row(16).apply { gravity = Gravity.NO_GRAVITY }
        body.addView(topics, lp(0, MATCH, 1f))
        body.addView(ScrollView(this).apply { addView(insp) }, lp(dp(360), MATCH))
        v.addView(body, lp(MATCH, 0, 1f))
        return v
    }

    // ------------------------------------------------------------------ tools: wifi, schedules, self-test
    private fun buildTools(p: LinearLayout) {
        // ---- event log ----
        p.addView(divider(), lp(MATCH, dp(1)).apply { topMargin = dp(8) })
        p.addView(tv("EVENT LOG", 12f, MUTED, bold = true))
        p.addView(tv("Live record of commands, follow decisions, ToF and detections. Copy it here to debug behaviour.", 12f, MUTED))
        val lv = tv("", 11f, Color.parseColor("#C9CED6"), mono = true).apply {
            background = rounded(FIELD, 12); setPadding(dp(10), dp(10), dp(10), dp(10)); setTextIsSelectable(true)
        }
        logView = lv
        p.addView(ScrollView(this).apply { addView(lv) }, lp(MATCH, dp(170)))
        val lr = row(8)
        lr.addView(btn("Copy log", BTN, TX) {
            val txt = synchronized(logBuf) { logBuf.toList().joinToString("\n") }
            val cm = getSystemService(Context.CLIPBOARD_SERVICE) as ClipboardManager
            cm.setPrimaryClip(ClipData.newPlainText("Scout log", txt))
            toast("Log copied")
        }, lp(0, dp(44), 1f))
        lr.addView(btn("Clear", BTN, TX) { synchronized(logBuf) { logBuf.clear() }; lv.text = "" }, lp(0, dp(44), 1f))
        p.addView(lr, lp(MATCH, WRAP))

        // ---- onboard vision (runs on the robot's own processor)
        p.addView(divider(), lp(MATCH, dp(1)).apply { topMargin = dp(8) })
        p.addView(tv("ONBOARD VISION", 12f, MUTED, bold = true))
        p.addView(tv("The robot's own detector (TensorFlow Lite on its CPU). Boxes are drawn on the live picture.", 12f, MUTED))
        val sw1 = Switch(this).apply {
            text = "Robot detection"; textSize = 15f; setTextColor(TX); isChecked = vision.isEnabled("robot_ai")
            setOnCheckedChangeListener { _, on -> setRobotAi(on); paintVision() }
        }
        val sw2 = Switch(this).apply {
            text = "Show boxes"; textSize = 15f; setTextColor(TX); isChecked = showBoxes
            setOnCheckedChangeListener { _, on ->
                showBoxes = on
                prefs.edit().putBoolean("showBoxes", on).apply()
                if (!on) { this@MainActivity.overlay.show(emptyList(), frameW, frameH); diagOverlay?.show(emptyList(), frameW, frameH) }
            }
        }
        p.addView(sw1, lp(MATCH, dp(44)))
        p.addView(sw2, lp(MATCH, dp(44)))
        val pv = FrameLayout(this).apply { background = rounded(Color.parseColor("#07090B"), 12, LINE); clipToOutline = true }
        val img = ImageView(this).apply { scaleType = ImageView.ScaleType.FIT_CENTER; contentDescription = "Robot camera with detections" }
        val ov = DetectionOverlay(this)
        pv.addView(img, FrameLayout.LayoutParams(MATCH, MATCH))
        pv.addView(ov, FrameLayout.LayoutParams(MATCH, MATCH))
        diagPreview = img
        diagOverlay = ov
        p.addView(pv, lp(MATCH, dp(200)))
        detRate = tv("Robot detector: –", 12f, MUTED, mono = true)
        detText = tv("Onboard detection is off", 13f, TX, mono = true)
        p.addView(detRate)
        p.addView(detText)

        // ---- robot shell (SSH)
        p.addView(divider(), lp(MATCH, dp(1)).apply { topMargin = dp(8) })
        p.addView(tv("ROBOT SHELL (SSH)", 12f, MUTED, bold = true))
        p.addView(tv("Runs a command on the robot and shows the answer. Use Copy to paste it into the chat. Commands can change the robot, so be careful with your own.", 12f, MUTED))
        shellUser = EditText(this).apply {
            setText(prefs.getString("sshUser", "linaro"))
            hint = "SSH user (root or linaro)"
            setHintTextColor(MUTED); setTextColor(TX); textSize = 14f; isSingleLine = true
            inputType = InputType.TYPE_CLASS_TEXT or InputType.TYPE_TEXT_FLAG_NO_SUGGESTIONS
            background = rounded(FIELD, 12, Color.parseColor("#2C313A")); setPadding(dp(12), 0, dp(12), 0)
        }
        p.addView(shellUser, lp(MATCH, dp(44)))
        shellPass = EditText(this).apply {
            setText(prefs.getString("sshPass", "linaro"))
            hint = "SSH password (root)"
            setHintTextColor(MUTED); setTextColor(TX); textSize = 14f; isSingleLine = true
            inputType = InputType.TYPE_CLASS_TEXT or InputType.TYPE_TEXT_VARIATION_PASSWORD
            background = rounded(FIELD, 12, Color.parseColor("#2C313A")); setPadding(dp(12), 0, dp(12), 0)
        }
        p.addView(shellPass, lp(MATCH, dp(44)))
        val presets = listOf(
            "AI models" to "ls -la /var/roller_eye/tflite/",
            "AI labels" to "cat /var/roller_eye/tflite/labelmap.txt; echo ---; cat /var/roller_eye/tflite/labelquantmap.txt",
            "System" to "uname -a; grep -iE 'model name|hardware|processor|features' /proc/cpuinfo | head -12; free -m; df -h; uptime",
            "Processes" to "ps | grep -iE 'node|ros' | grep -v grep",
            "Config files" to "ls -la /var/roller_eye/ /var/roller_eye/config/",
            "Motor log" to "dmesg | grep -iE 'motor|pwm|i2c' | tail -30"
        )
        val pr = row(6)
        presets.forEach { (label, cmd) -> pr.addView(btn(label, BTN, TX, 12f) { shellCmd.setText(cmd); runShell(cmd) }, lp(WRAP, dp(40))) }
        p.addView(HorizontalScrollView(this).apply { isHorizontalScrollBarEnabled = false; addView(pr) }, lp(MATCH, WRAP))
        shellCmd = EditText(this).apply {
            hint = "Command, e.g. ls /var/roller_eye"
            setHintTextColor(MUTED); setTextColor(TX); textSize = 14f; typeface = Typeface.MONOSPACE; isSingleLine = true
            inputType = InputType.TYPE_CLASS_TEXT or InputType.TYPE_TEXT_FLAG_NO_SUGGESTIONS
            background = rounded(FIELD, 12, Color.parseColor("#2C313A")); setPadding(dp(12), 0, dp(12), 0)
        }
        val cr = row(8)
        cr.addView(shellCmd, lp(0, dp(44), 1f))
        cr.addView(btn("Run", ACCENT, RAIL) { runShell(shellCmd.text.toString()) }, lp(WRAP, dp(44)))
        p.addView(cr, lp(MATCH, WRAP))
        shellOut = tv("", 11f, Color.parseColor("#C9CED6"), mono = true).apply {
            background = rounded(FIELD, 12); setPadding(dp(10), dp(10), dp(10), dp(10)); setTextIsSelectable(true)
        }
        p.addView(shellOut, lp(MATCH, WRAP))
        p.addView(btn("Copy output", BTN, TX) {
            val cm = getSystemService(Context.CLIPBOARD_SERVICE) as ClipboardManager
            cm.setPrimaryClip(ClipData.newPlainText("Scout shell", "$ ${shellCmd.text}\n${shellOut.text}"))
            toast("Output copied")
        }, lp(MATCH, dp(44)))

        p.addView(divider(), lp(MATCH, dp(1)).apply { topMargin = dp(8) })
        p.addView(tv("HOME WI-FI", 12f, MUTED, bold = true))
        p.addView(tv("Moves the robot from its own hotspot onto your home network. Afterwards connect this device to home Wi-Fi and tap Scan network.", 12f, MUTED))
        fun field(hint: String, password: Boolean) = EditText(this).apply {
            this.hint = hint
            setHintTextColor(MUTED)
            setTextColor(TX)
            textSize = 15f
            isSingleLine = true
            inputType = if (password) InputType.TYPE_CLASS_TEXT or InputType.TYPE_TEXT_VARIATION_PASSWORD else InputType.TYPE_CLASS_TEXT
            background = rounded(FIELD, 12, Color.parseColor("#2C313A"))
            setPadding(dp(12), 0, dp(12), 0)
        }
        ssidEdit = field("Network name (SSID)", false)
        wifiPassEdit = field("Wi-Fi password", true)
        val sr = row(8)
        sr.addView(ssidEdit, lp(0, dp(44), 1f))
        sr.addView(btn("List", BTN, TX) { listWifi() }, lp(WRAP, dp(44)))
        p.addView(sr, lp(MATCH, WRAP))
        p.addView(wifiPassEdit, lp(MATCH, dp(44)))
        p.addView(btn("Join home Wi-Fi", ACCENT, RAIL) { joinWifi() }, lp(MATCH, dp(44)))

        p.addView(divider(), lp(MATCH, dp(1)).apply { topMargin = dp(8) })
        p.addView(tv("AUTOMATIC DRIVING", 12f, MUTED, bold = true))
        p.addView(tv("The robot drives by itself for scheduled patrols (set up earlier in the Moorebot app) and when the battery is low (returns to the charger).", 12f, MUTED))
        p.addView(btn("Show scheduled patrols", BTN, TX) { showSchedules() }, lp(MATCH, dp(44)))

        p.addView(divider(), lp(MATCH, dp(1)).apply { topMargin = dp(8) })
        p.addView(tv("SELF-TEST", 12f, MUTED, bold = true))
        p.addView(btn("Run motor self-test", BTN, TX) { selfTest() }, lp(MATCH, dp(44)))
    }

    private fun runShell(cmd: String) {
        val ip = prefs.getString("ip", "") ?: ""
        if (ip.isEmpty()) { toast("Run test first"); return }
        if (cmd.isBlank()) return
        val pw = shellPass.text.toString()
        val user = shellUser.text.toString().trim().ifBlank { "root" }
        prefs.edit().putString("sshPass", pw).putString("sshUser", user).apply()
        shellOut.text = "running…"
        pool.execute {
            val out = try { RobotShell.run(ip, user, pw, cmd) } catch (e: Exception) { "SSH error: ${e.message}" }
            ui.post { shellOut.text = out.ifBlank { "(no output)" } }
        }
    }

    private fun listWifi() {
        val r = ros ?: run { toast("Run test first"); return }
        toast("Robot is scanning…")
        pool.execute {
            try {
                val nets = Decode.wifiList(r.callService("/WiFiNode/wifi_scan_list", ByteArray(0)))
                ui.post {
                    if (nets.isEmpty()) { toast("Robot found no networks"); return@post }
                    AlertDialog.Builder(this)
                        .setTitle("Networks the robot sees")
                        .setItems(nets.map { "${it.first}   (${it.second} dBm)" }.toTypedArray()) { _, i -> ssidEdit.setText(nets[i].first) }
                        .show()
                }
            } catch (e: Exception) {
                ui.post { toast("Scan failed: ${e.message}") }
            }
        }
    }

    private fun joinWifi() {
        val r = ros ?: run { toast("Run test first"); return }
        val ssid = ssidEdit.text.toString().trim()
        val key = wifiPassEdit.text.toString()
        if (ssid.isEmpty()) { toast("Enter the network name"); return }
        AlertDialog.Builder(this)
            .setTitle("Move the robot to \"$ssid\"?")
            .setMessage("The robot leaves its hotspot and joins your home Wi-Fi. If the name or password is wrong, press the Wi-Fi button on the robot to get its hotspot back.")
            .setNegativeButton("Cancel", null)
            .setPositiveButton("Join") { _, _ ->
                pool.execute {
                    try {
                        // switch_wifi_ssidkey: int8 mode (1 = station), string ssid, string key
                        val body = byteArrayOf(1) + Decode.rosString(ssid) + Decode.rosString(key)
                        r.callService("/WiFiNode/switch_wifi_ssidkey", body)
                        ui.post { diagStatus.text = "Robot is joining $ssid. Connect this device to $ssid, wait ~1 min, then tap Scan network." }
                    } catch (e: Exception) {
                        ui.post { diagStatus.text = "Sent to the robot (${e.message}). Connect this device to $ssid, wait ~1 min, then tap Scan network." }
                    }
                }
            }.show()
    }

    private data class Task(val id: Int, val name: String, val type: String, val days: List<Int>, val time: String, val active: Boolean)

    /** sched_list response: task[] (see roller_eye/msg/task.msg) */
    private fun parseTasks(d: ByteArray): List<Task> {
        val bb = ByteBuffer.wrap(d).order(ByteOrder.LITTLE_ENDIAN)
        fun str(): String { val n = bb.int; val s = String(d, bb.position(), n, Charsets.UTF_8); bb.position(bb.position() + n); return s }
        val n = bb.int
        val out = ArrayList<Task>()
        repeat(n) {
            val id = bb.int
            val name = str()
            val type = str()
            bb.get() // repeateType
            val nd = bb.int
            val days = (0 until nd).map { bb.get().toInt() }
            bb.int // year
            bb.get(); bb.get() // month, day
            val hh = bb.get().toInt(); val mm = bb.get().toInt(); bb.get()
            bb.int // expire
            str() // param
            bb.get() // notice
            val active = bb.get().toInt() != 0
            out.add(Task(id, name, type, days, String.format(Locale.US, "%02d:%02d", hh, mm), active))
        }
        return out
    }

    private fun showSchedules() {
        val r = ros ?: run { toast("Run test first"); return }
        pool.execute {
            try {
                val req = Decode.int32(0) + Decode.int32(100) + Decode.rosString("patrol")
                val tasks = parseTasks(r.callService("/SchedNode/sched_list", req))
                ui.post {
                    if (tasks.isEmpty()) {
                        AlertDialog.Builder(this).setTitle("Scheduled patrols").setMessage("None. The robot has no timed patrols.")
                            .setPositiveButton("OK", null).show()
                        return@post
                    }
                    val lines = tasks.joinToString("\n") {
                        "• ${it.name.ifBlank { "Patrol ${it.id}" }} at ${it.time}${if (it.days.isNotEmpty()) " on days ${it.days.joinToString(",")}" else ""}${if (it.active) "" else " (off)"}"
                    }
                    AlertDialog.Builder(this)
                        .setTitle("Scheduled patrols (${tasks.size})")
                        .setMessage(lines)
                        .setNegativeButton("Keep", null)
                        .setPositiveButton("Delete all") { _, _ -> deleteSchedules(r, tasks.map { it.id }) }
                        .show()
                }
            } catch (e: Exception) {
                ui.post { toast("Could not read schedules: ${e.message}") }
            }
        }
    }

    private fun deleteSchedules(r: Ros, ids: List<Int>) {
        pool.execute {
            try {
                val bb = ByteBuffer.allocate(4 + 4 * ids.size).order(ByteOrder.LITTLE_ENDIAN)
                bb.putInt(ids.size)
                ids.forEach { bb.putInt(it) }
                r.callService("/SchedNode/sched_delete", bb.array())
                ui.post { toast("Deleted ${ids.size} scheduled patrol(s)") }
            } catch (e: Exception) {
                ui.post { toast("Delete failed: ${e.message}") }
            }
        }
    }

    private fun selfTest() {
        val r = ros ?: run { toast("Run test first"); return }
        AlertDialog.Builder(this)
            .setTitle("Run the robot's self-test?")
            .setMessage("Put the robot on its charging station first. It drives off the station and beeps while it tests the motors and sensors.")
            .setNegativeButton("Cancel", null)
            .setPositiveButton("Start") { _, _ ->
                diagStatus.text = "Self-test running…"
                pool.execute {
                    try {
                        val ret = ByteBuffer.wrap(r.callService("/BistNode/start_bist", Decode.int32(1), 180_000)).order(ByteOrder.LITTLE_ENDIAN).int
                        val res = r.callService("/BistNode/get_bist_result", ByteArray(0))
                        val n = ByteBuffer.wrap(res).order(ByteOrder.LITTLE_ENDIAN).int
                        val text = String(res, 4, minOf(n, res.size - 4), Charsets.UTF_8)
                        ui.post {
                            diagStatus.text = "Self-test ${if (ret == 0) "passed" else "reported a problem (code $ret)"}"
                            AlertDialog.Builder(this).setTitle("Self-test result").setMessage(text.ifBlank { "(no details)" })
                                .setPositiveButton("OK", null).show()
                        }
                    } catch (e: Exception) {
                        ui.post { diagStatus.text = "Self-test failed: ${e.message}" }
                    }
                }
            }.show()
    }

    // ------------------------------------------------------------------ diagnose
    private fun paintPorts() {
        ports.forEachIndexed { i, (p, n) ->
            val s = portState[i]
            val c = portCells[i]
            c.text = "$p  ${if (s == "open") "open" else if (s == "closed") "closed" else "…"}\n$n"
            c.background = rounded(if (s == "open") OK_BG else if (s == "closed") BAD_BG else PANEL, 14, LINE)
            c.setTextColor(if (s == "open") OK else if (s == "closed") BAD else TX)
        }
    }

    private fun runTest(ip: String, quiet: Boolean) {
        prefs.edit().putString("ip", ip).apply()
        ipEdit.setText(ip)
        ipLabel.text = "$ip · ROS :${Ros.MASTER_PORT}"
        diagStatus.text = "Testing $ip …"
        portState = ports.map { "?" }.toMutableList()
        paintPorts()
        pool.execute {
            val futures = ports.map { (p, _) -> pool.submit<Boolean> { Ros.portOpen(ip, p) } }
            val res = futures.map { try { it.get(3, TimeUnit.SECONDS) } catch (_: Exception) { false } }
            ui.post {
                portState = res.map { if (it) "open" else "closed" }.toMutableList()
                paintPorts()
            }
            if (!res[1]) {
                ui.post {
                    diagStatus.text = "Port 11311 is closed: wrong IP, robot asleep, or not on this Wi-Fi."
                    masterLine.text = "ROS MASTER  ·  not reachable"
                    setStatus(false, "Not connected")
                    if (quiet) toast("Robot not reachable at $ip")
                }
                return@execute
            }
            try {
                val r = Ros(ip)
                val si = r.systemInfo()
                ros = r
                info = si
                ui.post {
                    diagStatus.text = "Connected to $ip. Tap Grab on any topic to see what it sends."
                    masterLine.text = "ROS MASTER  ·  connected  ·  ${si.nodes.size} nodes · ${si.topics.size} topics · ${si.services.size} services"
                    fillTopics(si)
                    setStatus(true, "Connected · local")
                }
                logln("CONNECTED $ip  nodes=${si.nodes.size} topics=${si.topics.size}")
                val tt = twistTopic(si)
                try {
                    pub?.ensure(ip, tt)
                    ui.post { telOut?.text = tt }
                } catch (e: Exception) {
                    ui.post { telOut?.text = "drive error"; toast("Drive setup failed: ${e.message}") }
                }
                ui.post { startLoops() }
                if (vision.isEnabled("robot_ai")) ui.post { setRobotAi(true) }
            } catch (e: Exception) {
                ui.post {
                    diagStatus.text = "Port 11311 is open but ROS did not answer: ${e.message}"
                    masterLine.text = "ROS MASTER  ·  error"
                    setStatus(false, "ROS error")
                }
            }
        }
    }

    private fun twistTopic(si: SystemInfo): String {
        val cands = si.topics.filter { it.type == TwistPublisher.TYPE && it.subs.any { s -> s != Ros.CALLER } }
        return cands.firstOrNull { it.name == "/cmd_vel" }?.name ?: cands.firstOrNull()?.name ?: "/cmd_vel"
    }

    private fun fillTopics(si: SystemInfo) {
        topicList.removeAllViews()
        val pw = if (phone) 56 else 70
        val bw = if (phone) 72 else 84
        for (t in si.topics) {
            val r = row(8).apply { setPadding(dp(4), dp(6), dp(4), dp(6)) }
            val names = col()
            names.addView(tv(t.name, 13f, TX, bold = true, mono = true).apply { maxLines = 1 })
            names.addView(tv(t.type, 12f, MUTED, mono = true).apply { maxLines = 1 })
            r.addView(names, lp(0, WRAP, 1f))
            val pubs = t.pubs.count { it != Ros.CALLER }
            r.addView(tv("$pubs / ${t.subs.size}", 12f, Color.parseColor("#C9CED6"), mono = true), lp(dp(pw), WRAP))
            val action = actionTopics[t.name]
            when {
                action != null -> r.addView(btn("Action", BG, MUTED, 12f) {
                    toast("Grab is blocked: listening to this topic $action")
                }, lp(dp(bw), dp(40)))
                pubs > 0 -> r.addView(btn("Grab", BTN, TX, 12f) { grab(t) }, lp(dp(bw), dp(40)))
                else -> r.addView(View(this), lp(dp(bw), dp(40)))
            }
            topicList.addView(r, lp(MATCH, WRAP))
            topicList.addView(divider(), lp(MATCH, dp(1)))
        }
    }

    private fun grab(t: TopicInfo) {
        val r = ros ?: return
        if (t.name in actionTopics) return
        inspected = t
        inspName.text = t.name
        inspMeta.text = "${t.type} · from ${t.pubs.firstOrNull { it != Ros.CALLER } ?: "?"}"
        inspValue.text = "waiting for a message…"
        inspHex.text = ""
        inspImage.visibility = View.GONE
        if (!landscape || phone) inspPanel?.let { p -> diagScroll?.smoothScrollTo(0, p.top) }
        pool.execute {
            try {
                val (d, type) = r.subscribe(t).use { s -> s.next() to s.type }
                val res = Decode.describe(type, d)
                val bmp = res.jpeg?.let { BitmapFactory.decodeByteArray(it, 0, it.size) }
                ui.post {
                    if (inspected != t) return@post
                    inspValue.text = res.value
                    inspHex.text = "${d.size} bytes\n${res.hex}"
                    if (bmp != null) { inspImage.setImageBitmap(bmp); inspImage.visibility = View.VISIBLE }
                }
            } catch (e: Exception) {
                ui.post { if (inspected == t) inspValue.text = "No message: ${e.message}" }
            }
        }
    }

    private fun copyReport() {
        val si = info
        val sb = StringBuilder("Scout Control diagnostics ${SimpleDateFormat("yyyy-MM-dd HH:mm", Locale.US).format(Date())}\n")
        sb.append("Robot: ${prefs.getString("ip", "")}\nPorts: ")
        sb.append(ports.mapIndexed { i, (p, n) -> "$p $n=${portState[i]}" }.joinToString(", ")).append('\n')
        sb.append("Wheel fix: assist=$assist gyroSign=$gyroSign turnTrim=$yawTrim sideTrim=$sideTrim\n")
        if (si == null) sb.append("ROS master: not connected\n") else {
            sb.append("Nodes: ${si.nodes.joinToString(", ")}\n\nTopics (pub/sub):\n")
            si.topics.forEach { sb.append("${it.name}  [${it.type}]  ${it.pubs.size}/${it.subs.size}  pubs=${it.pubs} subs=${it.subs}\n") }
            sb.append("\nServices:\n").append(si.services.joinToString("\n"))
        }
        if (inspected != null) sb.append("\n\nLast grab ${inspName.text}: ${inspValue.text}\n${inspHex.text}")
        val cm = getSystemService(Context.CLIPBOARD_SERVICE) as ClipboardManager
        cm.setPrimaryClip(ClipData.newPlainText("Scout report", sb.toString()))
        toast("Report copied: paste it into the chat")
    }

    private fun scan() {
        val me = NetworkInterface.getNetworkInterfaces().toList()
            .filter { it.isUp && !it.isLoopback }
            .flatMap { it.inetAddresses.toList() }
            .firstOrNull { it is Inet4Address && it.isSiteLocalAddress }?.hostAddress
        if (me == null) { toast("Not on a Wi-Fi network"); return }
        val prefix = me.substringBeforeLast('.')
        diagStatus.text = "Scanning $prefix.1–254 for a ROS master…"
        pool.execute {
            val scanPool = Executors.newFixedThreadPool(48)
            val futures = (1..254).map { n ->
                val ip = "$prefix.$n"
                scanPool.submit<String?> { if (ip != me && Ros.portOpen(ip, Ros.MASTER_PORT, 500)) ip else null }
            }
            val found = futures.mapNotNull { try { it.get() } catch (_: Exception) { null } }
            scanPool.shutdown()
            ui.post {
                if (found.isEmpty()) diagStatus.text = "No robot found on $prefix.x. Is the Scout awake and on this Wi-Fi?"
                else {
                    ipEdit.setText(found.first())
                    diagStatus.text = "Found: ${found.joinToString(", ")}. Tap Run test."
                }
            }
        }
    }

    // ------------------------------------------------------------------ drive
    private fun setStatus(ok: Boolean, text: String) {
        statusChip.text = text
        statusChip.background = rounded(if (ok) OK_BG else BAD_BG, 99)
        statusChip.setTextColor(if (ok) OK else BAD)
    }

    /**
     * Wheel-fault compensation. Trim adds turn/side in proportion to forward speed;
     * heading hold (gyro) keeps the robot on the heading it had when you stopped steering.
     */
    private fun tofClose(): Boolean { val d = smTof; return !d.isNaN() && d > 0.02f && d < 0.14f }

    private fun compensate(forward: Double, turn: Double, side: Double, userTurning: Boolean): Triple<Double, Double, Double> {
        var fwd = forward
        tofGated = false
        if (fwd > 0 && tofClose()) { fwd = 0.0; tofGated = true }
        var t = turn + yawTrim * fwd / 0.1
        val s = side + sideTrim * fwd / 0.1
        if (assist && gyroSign != 0f) {
            val yaw = yawRaw * gyroSign
            if (userTurning || abs(fwd) < 0.01) {
                holdActive = false
            } else {
                if (!holdActive) { holdActive = true; holdTarget = yaw }
                val err = holdTarget - yaw
                t += (2.0 * err).coerceIn(-1.2, 1.2)
            }
        }
        return Triple(fwd, t, s)
    }

    private fun onJoystick(x: Float, y: Float) {
        cancelAutoModes()
        val sp = speeds[speedIdx]
        val forward = y * sp
        val turn = -x * sp * 4
        val userTurning = abs(x) > 0.15
        // learn the gyro direction the first time you turn on the spot
        if (assist && gyroSign == 0f && abs(turn) > 0.2 && abs(forward) < 0.05) {
            calibAcc += Math.signum(turn) * gyroZ
            calibN++
            if (calibN >= 6) {
                val avg = calibAcc / calibN
                if (abs(avg) > 0.1) {
                    gyroSign = if (avg > 0) 1f else -1f
                    prefs.edit().putFloat("gyroSign", gyroSign).apply()
                    toast("Gyro calibrated: heading hold is active")
                }
                calibAcc = 0.0; calibN = 0
            }
        }
        val (f, t, s) = compensate(forward, turn, 0.0, userTurning)
        pub?.drive(f, t, s)
        telLin?.text = f2(f)
        telTurn?.text = f2(t)
        if (pub?.subscribers?.isEmpty() != false) telSafety?.apply { text = "robot not listening"; setTextColor(BAD) }
        else if (tofGated) telSafety?.apply { text = String.format(Locale.US, "obstacle %.2f m", tofM); setTextColor(BAD) }
        else telSafety?.apply { text = if (assist && gyroSign != 0f) "Heading hold" else "Dead-man 0.4 s"; setTextColor(OK) }
    }

    private fun onJoystickRelease() {
        pub?.stop()
        holdActive = false
        telLin?.text = "0.00"
        telTurn?.text = "0.00"
    }

    /** STOP: stops our commands and cancels anything the robot is doing on its own. */
    private fun stopAll() {
        releaseSticks()
        pub?.stop()
        cancelDock()
        if (lookOn) { lookOn = false; paintLookBtn() }
        if (comeOn) { comeOn = false; followHandler.removeCallbacks(comeRunnable); paintComeBtn() }
        val r = ros
        if (r != null) pool.execute {
            for (srv in listOf("/NavPathNode/nav_cancel", "/NavPathNode/nav_patrol_stop", "/CoreNode/nav_cancel")) {
                try { r.callService(srv, ByteArray(0), 3000) } catch (_: Exception) {}
            }
        }
        logln("STOP (all)")
        toast("Stopped")
    }

    // ---- Follow ----
    private fun setFollow(on: Boolean) {
        followOn = on
        paintFollowBtn()
        if (on) {
            if (ros == null) { toast("Run test first"); followOn = false; paintFollowBtn(); return }
            if (!vision.isEnabled("robot_ai")) { setRobotAi(true); paintVision() }
            if (comeOn) setCome(false)
            tgtStamp = 0; smCx = 0f; smH = 0f
            followHandler.removeCallbacks(followRunnable)
            followHandler.post(followRunnable)
            logln("FOLLOW on")
            toast("Follow on (person/cat/dog)")
        } else {
            followHandler.removeCallbacks(followRunnable)
            pub?.stop()
            logln("FOLLOW off")
        }
    }

    private val followRunnable = object : Runnable {
        override fun run() {
            if (!followOn) return
            if (ros != null) {
                val age = System.currentTimeMillis() - tgtStamp
                if (age < 1200) {
                    // smooth the detector signal (it updates only ~1.6x/s and jumps around)
                    smCx += 0.45f * ((tgtCx - 0.5f) - smCx)
                    smH += 0.45f * (tgtH - smH)
                    lastSeenSide = if (smCx >= 0f) 1f else -1f
                    val absCx = abs(smCx)
                    // steer WHILE driving (unicycle): curve toward the target instead of stop-turn-stop,
                    // so a veer from the dead wheel is corrected on the move and we don't lose the target
                    val turn = if (absCx > 0.06f) {
                        val mag = (absCx * 1.9f).coerceIn(0.22f, 0.6f)
                        (if (smCx > 0f) -mag else mag).toDouble()
                    } else 0.0
                    val approach = when {
                        smH < followSize - 0.12f -> 0.12    // far: approach
                        smH > followSize + 0.16f -> -0.05   // almost touching: ease back
                        else -> 0.0                          // comfortable band: hold
                    }
                    // slow the forward part when far off-centre, so it curves tighter rather than arcing wide
                    val slow = (1f - (absCx * 1.8f).coerceIn(0f, 0.8f))
                    val fwd = if (approach > 0) approach * slow else approach
                    robotControl.drive(fwd, turn)
                    val tnow = System.currentTimeMillis()
                    if (tnow - followLogAt > 400) {
                        followLogAt = tnow
                        logln(String.format(Locale.US, "FOLLOW cx=%+.2f h=%.2f tof=%.2f -> fwd=%.2f turn=%+.2f", smCx, smH, smTof, fwd, turn))
                    }
                    telSafety?.apply {
                        text = when {
                            tofGated -> "Follow · obstacle"
                            fwd > 0 && absCx > 0.12f -> "Follow · tracking"
                            fwd > 0 -> "Follow · closing"
                            fwd < 0 -> "Follow · backing"
                            absCx > 0.12f -> "Follow · aiming"
                            else -> "Follow · holding"
                        }
                        setTextColor(if (tofGated) BAD else OK)
                    }
                } else if (age < 4000) {
                    // briefly lost: rotate toward where the target last was, to re-acquire
                    val turn = (-lastSeenSide * 0.35f).toDouble()
                    robotControl.drive(0.0, turn)
                    if (System.currentTimeMillis() - followLogAt > 400) {
                        followLogAt = System.currentTimeMillis()
                        logln(String.format(Locale.US, "FOLLOW search (lost %.1fs) turn=%+.2f", age / 1000f, turn))
                    }
                    telSafety?.apply { text = "Follow · searching"; setTextColor(ACCENT) }
                } else {
                    pub?.stop()
                    telSafety?.apply { text = "Follow · lost"; setTextColor(MUTED) }
                }
            }
            followHandler.postDelayed(this, 200)
        }
    }

    private fun paintFollowBtn() {
        if (!::followBtn.isInitialized) return
        followBtn.text = if (followOn) "Follow: on" else "Follow"
        followBtn.background = rounded(if (followOn) AMBER_BG else PANEL, 12)
        followBtn.setTextColor(if (followOn) ACCENT else TX)
    }

    private fun showFollowSettings() {
        val p = col(10).apply { setPadding(dp(20), dp(14), dp(20), dp(4)) }
        p.addView(tv("Follow distance", 15f, TX, bold = true))
        val lbl = tv("", 13f, MUTED)
        fun desc() = when { followSize >= 0.68f -> "Close"; followSize >= 0.55f -> "Medium"; followSize >= 0.48f -> "Far"; else -> "Very far" }
        lbl.text = desc()
        p.addView(lbl)
        val bar = android.widget.SeekBar(this).apply {
            max = 100
            progress = (((followSize - 0.45f) / (0.78f - 0.45f)) * 100).toInt().coerceIn(0, 100)
            setOnSeekBarChangeListener(object : android.widget.SeekBar.OnSeekBarChangeListener {
                override fun onProgressChanged(sb: android.widget.SeekBar, v: Int, u: Boolean) {
                    followSize = 0.45f + (v / 100f) * (0.78f - 0.45f)
                    lbl.text = desc()
                }
                override fun onStartTrackingTouch(sb: android.widget.SeekBar) {}
                override fun onStopTrackingTouch(sb: android.widget.SeekBar) {}
            })
        }
        p.addView(bar, lp(MATCH, WRAP))
        p.addView(tv("Left = follow from farther, right = closer. Long-press Follow to reach this again.", 12f, MUTED))
        AlertDialog.Builder(this)
            .setTitle("Follow settings")
            .setView(p)
            .setPositiveButton("Done") { _, _ -> prefs.edit().putFloat("followSize", followSize).apply() }
            .show()
    }

    // ---- Come to me ----
    private fun setCome(on: Boolean) {
        comeOn = on
        paintComeBtn()
        if (on) {
            if (ros == null) { toast("Run test first"); comeOn = false; paintComeBtn(); return }
            if (followOn) setFollow(false)
            if (lookOn) setLook(false)
            if (!vision.isEnabled("robot_ai")) { setRobotAi(true); paintVision() }
            smCx = 0f; smH = 0f; arrivedCount = 0; comeStart = System.currentTimeMillis(); tgtStamp = 0
            followHandler.removeCallbacks(comeRunnable)
            followHandler.post(comeRunnable)
            logln("COME to me start")
            toast("Come to me: searching")
        } else {
            followHandler.removeCallbacks(comeRunnable)
            pub?.stop()
            logln("COME off")
        }
    }

    private val comeRunnable = object : Runnable {
        override fun run() {
            if (!comeOn) return
            val now = System.currentTimeMillis()
            val age = now - tgtStamp
            if (age < 1200) {
                smCx += 0.45f * ((tgtCx - 0.5f) - smCx)
                smH += 0.45f * (tgtH - smH)
                lastSeenSide = if (smCx >= 0f) 1f else -1f
                val absCx = abs(smCx)
                val turn = if (absCx > 0.06f) {
                    val mag = (absCx * 1.9f).coerceIn(0.22f, 0.6f)
                    (if (smCx > 0f) -mag else mag).toDouble()
                } else 0.0
                val close = smH >= followSize - 0.04f
                if (close) arrivedCount++ else arrivedCount = 0
                if (arrivedCount >= 5) {
                    pub?.stop(); comeOn = false; paintComeBtn()
                    telSafety?.apply { text = "Arrived"; setTextColor(OK) }
                    logln("COME arrived h=" + String.format(Locale.US, "%.2f", smH))
                    toast("Arrived")
                    return
                }
                val slow = (1f - (absCx * 1.8f).coerceIn(0f, 0.8f))
                robotControl.drive(if (close) 0.0 else (0.12 * slow), turn)
                telSafety?.apply { text = "Come \u00b7 approaching"; setTextColor(OK) }
            } else if (now - comeStart < 25000) {
                robotControl.drive(0.0, 0.35)
                telSafety?.apply { text = "Come \u00b7 searching"; setTextColor(ACCENT) }
            } else {
                pub?.stop(); comeOn = false; paintComeBtn()
                telSafety?.apply { text = "Come \u00b7 no one found"; setTextColor(MUTED) }
                logln("COME timeout"); toast("No one found")
                return
            }
            followHandler.postDelayed(this, 200)
        }
    }

    private fun paintComeBtn() {
        if (!::comeBtn.isInitialized) return
        comeBtn.text = if (comeOn) "Coming\u2026" else "Come to me"
        comeBtn.background = rounded(if (comeOn) AMBER_BG else PANEL, 12)
        comeBtn.setTextColor(if (comeOn) ACCENT else TX)
    }

    // ---- Listen (robot mic) ----
    private fun toggleListen() {
        if (listener != null) { listener?.stop(); listener = null; paintListenBtn(); logln("LISTEN off"); return }
        val r = ros ?: run { toast("Run test first"); return }
        val t = topic("/CoreNode/aac") ?: run { toast("No audio topic on this robot"); return }
        listener = AudioListener({ r.subscribe(t) }, { m -> runOnUiThread { toast(m); logln("LISTEN: $m") } })
        listener?.start()
        paintListenBtn(); logln("LISTEN on"); toast("Listening to the robot")
    }

    private fun paintListenBtn() {
        if (!::listenBtn.isInitialized) return
        val on = listener != null
        listenBtn.text = if (on) "Listen: on" else "Listen"
        listenBtn.background = rounded(if (on) AMBER_BG else PANEL, 12)
        listenBtn.setTextColor(if (on) ACCENT else TX)
    }

    // ---- Look around ----
    /** Rotates in place in steps, pausing so the detector can scan each heading. */
    private fun setLook(on: Boolean) {
        if (on) {
            if (ros == null) { toast("Run test first"); return }
            if (followOn) setFollow(false)
            if (comeOn) setCome(false)
            lookOn = true; paintLookBtn()
            pool.execute { lookLoop() }
            logln("LOOK around start")
            toast("Looking around")
        } else {
            lookOn = false; paintLookBtn(); pub?.stop()
        }
    }

    private fun lookLoop() {
        try {
            val steps = 10
            for (i in 0 until steps) {
                if (!lookOn) break
                runOnUiThread { telSafety?.apply { text = "Look around ${i + 1}/$steps"; setTextColor(ACCENT) } }
                val end = System.currentTimeMillis() + 1000   // turn in place ~one step
                while (lookOn && System.currentTimeMillis() < end) { pub?.drive(0.0, 0.5, 0.0); Thread.sleep(150) }
                pub?.stop()
                var d = 0
                while (lookOn && d < 1500) { Thread.sleep(100); d += 100 }   // dwell to scan
            }
        } catch (_: InterruptedException) {
        } finally {
            pub?.stop()
            runOnUiThread { lookOn = false; paintLookBtn() }
        }
    }

    private fun paintLookBtn() {
        if (!::lookBtn.isInitialized) return
        lookBtn.text = if (lookOn) "Look: on" else "Look around"
        lookBtn.background = rounded(if (lookOn) AMBER_BG else PANEL, 12)
        lookBtn.setTextColor(if (lookOn) ACCENT else TX)
    }

    // ---- Voice ----
    private fun paintVoiceBtn() {
        if (!::voiceBtn.isInitialized) return
        val on = voice?.active == true
        voiceBtn.text = if (on) "Voice: on" else "Voice"
        voiceBtn.background = rounded(if (on) AMBER_BG else PANEL, 12)
        voiceBtn.setTextColor(if (on) ACCENT else TX)
    }

    private fun toggleVoice() {
        if (voice?.active == true) { voice?.stop(); return }
        if (checkSelfPermission(Manifest.permission.RECORD_AUDIO) != PackageManager.PERMISSION_GRANTED) {
            requestPermissions(arrayOf(Manifest.permission.RECORD_AUDIO), AUDIO_REQ)
            return
        }
        startVoice()
    }

    private fun startVoice() {
        if (voice == null) voice = VoiceController(this, { t -> onVoice(t) }, { _ -> paintVoiceBtn() },
            { msg -> runOnUiThread { if (!msg.startsWith("Listening") && !msg.startsWith("…")) toast(msg) } })
        if (voice?.available() != true) { toast("Speech recognition not available"); return }
        voice?.start()
        toast("Listening: stop / follow / kövess / dock / photo")
    }

    override fun onRequestPermissionsResult(req: Int, perms: Array<out String>, res: IntArray) {
        super.onRequestPermissionsResult(req, perms, res)
        if (req == AUDIO_REQ && res.isNotEmpty() && res[0] == PackageManager.PERMISSION_GRANTED) startVoice()
        else if (req == AUDIO_REQ) toast("Microphone permission needed for voice commands")
    }

    private fun onVoice(textRaw: String) {
        val t = textRaw.lowercase(Locale.ROOT)
        fun has(vararg k: String) = k.any { t.contains(it) }
        when {
            has("stop", "állj", "allj", "ne menj") -> { stopAll(); if (followOn) setFollow(false) }
            has("kövess", "kovess", "follow", "köves") -> setFollow(true)
            has("maradj", "stay", "elég", "eleg", "stop follow") -> setFollow(false)
            has("dock", "dokk", "haza", "töltő", "tolto") -> toggleDock()
            has("fotó", "foto", "photo", "kép", "kep", "picture") -> savePhoto()
            has("éjjel", "ejjel", "night", "sötét", "sotet") -> toggleNight()
            has("nézz körül", "nezz korul", "look around", "körülnéz", "korulnez", "scan") -> setLook(true)
            else -> { logln("VOICE heard (no match): $textRaw"); toast("Heard: $textRaw"); return }
        }
        logln("VOICE command: $textRaw")
        toast("✓ $textRaw")
    }

    /** Front distance sensor (sensor_msgs/Range): the trailing float32 is the range in metres. */
    private fun tofLoop(r: Ros, g: Int) {
        val t = topic("/SensorNode/tof") ?: return
        while (alive(g)) {
            try {
                r.subscribe(t).use { s ->
                    while (alive(g)) {
                        val d = s.next()
                        if (d.size >= 4) {
                            val range = ByteBuffer.wrap(d, d.size - 4, 4).order(ByteOrder.LITTLE_ENDIAN).float
                            if (!range.isNaN() && range in 0f..8f) {
                                tofM = range
                                smTof = if (smTof.isNaN()) range else smTof + 0.3f * (range - smTof)
                            }
                        }
                    }
                }
            } catch (_: Exception) {
                try { Thread.sleep(2000) } catch (_: InterruptedException) { return }
            }
        }
    }

    private fun showWheelDialog() {
        val p = col(10).apply { setPadding(dp(20), dp(12), dp(20), dp(4)) }
        p.addView(tv("For a weak or dead wheel. Drive forward slowly: if the robot curves, change Turn; if it drifts sideways, change Side.", 13f, MUTED))
        val sw = Switch(this).apply {
            text = "Heading hold (gyro)"
            textSize = 15f
            setTextColor(TX)
            isChecked = assist
        }
        p.addView(sw, lp(MATCH, dp(48)))
        val calib = tv("", 12f, MUTED)
        fun paintCalib() {
            calib.text = when {
                !sw.isChecked -> "Off: the robot only uses its own straight-line correction."
                gyroSign == 0f -> "Not calibrated: turn on the spot once (joystick left or right) to learn the gyro direction."
                else -> "Active: keeps the heading while you drive without steering."
            }
        }
        paintCalib()
        sw.setOnCheckedChangeListener { _, on ->
            assist = on
            prefs.edit().putBoolean("assist", on).apply()
            paintCalib()
            paintWheelBtn()
            if (on) startImu()
        }
        p.addView(calib)
        val live = tv("Gyro: waiting…", 13f, TX, mono = true)
        p.addView(live)
        imuLive = true
        startImu()
        val tick = object : Runnable {
            override fun run() {
                if (!imuLive) return
                live.text = String.format(Locale.US, "Gyro z %+.2f rad/s · heading %+.0f° · direction %s",
                    gyroZ, Math.toDegrees(yawRaw), if (gyroSign == 0f) "not learned" else if (gyroSign > 0) "+" else "−")
                ui.postDelayed(this, 200)
            }
        }
        ui.post(tick)
        p.addView(btn("Re-learn gyro direction", BTN, TX, 13f) {
            gyroSign = 0f
            prefs.edit().putFloat("gyroSign", 0f).apply()
            paintCalib()
        }, lp(MATCH, dp(44)))
        fun trimRow(label: String, get: () -> Double, set: (Double) -> Unit) {
            val r = row(8)
            r.addView(tv(label, 14f), lp(0, WRAP, 1f))
            val value = tv(String.format(Locale.US, "%+.2f", get()), 14f, TX, bold = true, mono = true).apply { gravity = Gravity.CENTER }
            fun step(d: Double) {
                set(Math.round((get() + d) * 100) / 100.0)
                value.text = String.format(Locale.US, "%+.2f", get())
                prefs.edit().putFloat("yawTrim", yawTrim.toFloat()).putFloat("sideTrim", sideTrim.toFloat()).apply()
                paintWheelBtn()
            }
            r.addView(btn("−", BTN, TX, 18f) { step(-0.05) }, lp(dp(48), dp(44)))
            r.addView(value, lp(dp(64), WRAP))
            r.addView(btn("+", BTN, TX, 18f) { step(0.05) }, lp(dp(48), dp(44)))
            p.addView(r, lp(MATCH, WRAP))
        }
        trimRow("Turn trim (+ left)", { yawTrim }, { yawTrim = it })
        trimRow("Side trim", { sideTrim }, { sideTrim = it })
        AlertDialog.Builder(this)
            .setTitle("Wheel fix")
            .setView(ScrollView(this).apply { addView(p) })
            .setNegativeButton("Reset trim") { _, _ ->
                yawTrim = 0.0; sideTrim = 0.0
                prefs.edit().putFloat("yawTrim", 0f).putFloat("sideTrim", 0f).apply()
                paintWheelBtn()
            }
            .setPositiveButton("Done", null)
            .setOnDismissListener { imuLive = false }
            .show()
    }

    private fun savePhoto() {
        val j = lastJpeg ?: run { toast("No camera picture yet"); return }
        try {
            val dir = getExternalFilesDir(Environment.DIRECTORY_PICTURES) ?: filesDir
            val f = File(dir, "scout_" + SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date()) + ".jpg")
            f.writeBytes(j)
            toast("Saved ${f.name}")
        } catch (e: Exception) {
            toast("Save failed: ${e.message}")
        }
    }

    // ------------------------------------------------------------------ background loops
    private fun topic(name: String): TopicInfo? = info?.topics?.firstOrNull { it.name == name && it.pubs.any { p -> p != Ros.CALLER } }

    private fun startLoops() {
        val r = ros ?: return
        if (!isResumedNow) return
        val g = generation.incrementAndGet()
        pool.execute { pingLoop(r, g) }
        pool.execute { cameraLoop(r, g) }
        pool.execute { batteryLoop(r, g) }
        pool.execute { objLoop(r, g) }
        pool.execute { activityLoop(r, g, "/patrol_status") }
        pool.execute { activityLoop(r, g, "/CoreNode/going_home_status") }
        pool.execute { tofLoop(r, g) }
        if (imuWanted()) pool.execute { imuLoop(r, g) }
    }

    private fun startImu() {
        val r = ros ?: return
        val g = generation.get()
        pool.execute { imuLoop(r, g) }
    }

    private fun imuWanted() = assist || imuLive

    private fun pingLoop(r: Ros, g: Int) {
        while (alive(g)) {
            try {
                val ms = r.ping()
                ui.post { latencyChip.text = "$ms ms"; setStatus(true, "Connected · local") }
            } catch (e: Exception) {
                ui.post { latencyChip.text = "– ms"; setStatus(false, "Connection lost") }
            }
            try { Thread.sleep(3000) } catch (_: InterruptedException) { return }
        }
    }

    private fun cameraLoop(r: Ros, g: Int) {
        val t = topic("/CoreNode/jpg") ?: info?.topics?.firstOrNull {
            val s = (it.name + " " + it.type).lowercase(Locale.US)
            (s.contains("jpg") || s.contains("jpeg") || s.contains("compressed")) && it.pubs.any { p -> p != Ros.CALLER }
        }
        if (t == null) {
            ui.post { cameraLabel.text = "No JPEG camera topic found" }
            return
        }
        var last = 0L
        while (alive(g)) {
            try {
                r.subscribe(t).use { s ->
                    ui.post { cameraLabel.text = "LIVE · ${t.name}" }
                    while (alive(g)) {
                        val d = s.next()
                        val now = System.currentTimeMillis()
                        if (now - last < 66) continue
                        val j = Decode.findJpeg(d) ?: continue
                        val bmp = BitmapFactory.decodeByteArray(j, 0, j.size) ?: continue
                        last = now
                        lastJpeg = j
                        frameW = bmp.width
                        frameH = bmp.height
                        ui.post {
                            cameraImage.setImageBitmap(bmp)
                            if (diagView.visibility == View.VISIBLE) diagPreview?.setImageBitmap(bmp)
                        }
                        vision.submit(bmp, now)
                    }
                }
            } catch (e: Exception) {
                ui.post { cameraLabel.text = "Camera: ${e.message ?: "no frames"}, retrying" }
                try { Thread.sleep(2000) } catch (_: InterruptedException) { return }
            }
        }
    }

    /** Robot's on-board detector, roller_eye/detect: seq, score, index, name, width, height, top, left, bottom, right, stamp. */
    private fun objLoop(r: Ros, g: Int) {
        val t = topic("/CoreNode/obj") ?: return
        while (alive(g)) {
            if (!vision.isEnabled("robot_ai")) {
                try { Thread.sleep(500) } catch (_: InterruptedException) { return }
                continue
            }
            try {
                r.subscribe(t).use { s ->
                    s.setTimeout(2000)
                    val recent = LinkedHashMap<String, Pair<Long, Detection>>()
                    var count = 0
                    var since = System.currentTimeMillis()
                    while (alive(g) && vision.isEnabled("robot_ai")) {
                        val d = try { s.next() } catch (_: java.net.SocketTimeoutException) { null }
                        val now = System.currentTimeMillis()
                        if (d != null) {
                            val bb = ByteBuffer.wrap(d).order(ByteOrder.LITTLE_ENDIAN)
                            bb.int
                            val score = bb.float
                            bb.int
                            val n = bb.int
                            val name = String(d, bb.position(), n, Charsets.UTF_8)
                            bb.position(bb.position() + n)
                            val w = bb.int.toFloat().coerceAtLeast(1f)
                            val h = bb.int.toFloat().coerceAtLeast(1f)
                            val top = bb.float; val left = bb.float; val bottom = bb.float; val right = bb.float
                            val det = Detection(name, score, RectF(left / w, top / h, right / w, bottom / h), "robot_ai")
                            recent[name] = now to det
                            count++
                        }
                        if (now - since >= 2000) {
                            val rate = count * 1000.0 / (now - since)
                            ui.post { detRate?.text = String.format(Locale.US, "Robot detector: %.1f results/s", rate) }
                            count = 0
                            since = now
                        }
                        recent.entries.removeAll { now - it.value.first > 700 }
                        vision.publishExternal("robot_ai", recent.values.map { it.second })
                    }
                }
            } catch (_: Exception) {
                try { Thread.sleep(2000) } catch (_: InterruptedException) { return }
            }
        }
    }

    /** Integrates gyro z (sensor_msgs/Imu angular_velocity.z) into yawRaw. */
    private fun imuLoop(r: Ros, g: Int) {
        val t = topic("/SensorNode/imu") ?: run { ui.post { toast("No gyro topic on this robot") }; return }
        if (!imuRunning.compareAndSet(false, true)) return
        try { imuLoopInner(r, g, t) } finally { imuRunning.set(false) }
    }

    private fun imuLoopInner(r: Ros, g: Int, t: TopicInfo) {
        var lastStamp = 0.0
        while (alive(g) && imuWanted()) {
            try {
                r.subscribe(t).use { s ->
                    while (alive(g) && imuWanted()) {
                        val d = s.next()
                        val bb = ByteBuffer.wrap(d).order(ByteOrder.LITTLE_ENDIAN)
                        bb.int // seq
                        val stamp = (bb.int.toLong() and 0xffffffffL) + (bb.int.toLong() and 0xffffffffL) / 1e9
                        val fl = bb.int
                        // skip frame_id, orientation (4 doubles), orientation covariance (9 doubles), angular x, y
                        val gzPos = 12 + 4 + fl + 32 + 72 + 16
                        if (d.size < gzPos + 8) continue
                        val gz = bb.getDouble(gzPos)
                        gyroZ = gz
                        if (lastStamp > 0) {
                            val dt = stamp - lastStamp
                            if (dt in 0.0..0.1) yawRaw += gz * dt
                        }
                        lastStamp = stamp
                    }
                }
            } catch (_: Exception) {
                try { Thread.sleep(2000) } catch (_: InterruptedException) { return }
            }
        }
    }

    private fun batteryLoop(r: Ros, g: Int) {
        val t = topic("/SensorNode/simple_battery_status") ?: return
        while (alive(g)) {
            try {
                r.subscribe(t).use { s ->
                    s.setTimeout(90_000) // the robot sends on change, or once a minute
                    while (alive(g)) {
                        val st = Decode.statusArray(s.next())
                        if (st.size < 2) continue
                        val state = when (st[0]) { 0 -> " · charging"; 2 -> " · full"; else -> "" }
                        ui.post {
                            batteryChip.text = "Battery ${st[1]} %$state"
                            batteryChip.setTextColor(if (st[1] <= 15) BAD else TX)
                        }
                    }
                }
            } catch (_: Exception) {
                try { Thread.sleep(3000) } catch (_: InterruptedException) { return }
            }
        }
    }

    /** Shows when the robot drives by itself: patrols and returning to the charger. */
    private fun activityLoop(r: Ros, g: Int, name: String) {
        val t = topic(name) ?: return
        while (alive(g)) {
            try {
                r.subscribe(t).use { s ->
                    s.setTimeout(600_000)
                    while (alive(g)) {
                        val d = s.next()
                        val bb = ByteBuffer.wrap(d).order(ByteOrder.LITTLE_ENDIAN)
                        val v = bb.int
                        val text: String? = if (name == "/patrol_status") {
                            val n = bb.int
                            val pname = String(d, 8, minOf(n, d.size - 8), Charsets.UTF_8)
                            if (v == 0) "Patrolling${if (pname.isNotBlank()) ": $pname" else ""} · STOP cancels" else null
                        } else {
                            if (v in listOf(1, 2, 3, 8)) "Returning to charger · STOP cancels" else null
                        }
                        ui.post {
                            if (text == null) activityChip.visibility = View.GONE
                            else { activityChip.text = text; activityChip.visibility = View.VISIBLE }
                        }
                    }
                }
            } catch (_: Exception) {
                try { Thread.sleep(3000) } catch (_: InterruptedException) { return }
            }
        }
    }

    // ------------------------------------------------------------------ night + dock
    private fun toggleNight() {
        val r = ros ?: run { toast("Not connected"); return }
        val turnOn = !nightOn
        pool.execute {
            try {
                // /CoreNode/adjust_light: 0 down, 1 up, 3 max, 4 auto
                r.callService("/CoreNode/adjust_light", Decode.int32(if (turnOn) 3 else 4))
                ui.post {
                    nightOn = turnOn
                    nightBtn.text = if (turnOn) "Night: max" else "Night IR"
                    nightBtn.background = rounded(if (turnOn) AMBER_BG else PANEL, 12)
                    nightBtn.setTextColor(if (turnOn) ACCENT else TX)
                }
            } catch (e: Exception) {
                ui.post { toast("Night IR failed: ${e.message}") }
            }
        }
    }

    private fun cancelDock() {
        val d = dockSub
        dockSub = null
        if (d != null) pool.execute { d.close() }
        if (::dockBtn.isInitialized) {
            dockBtn.text = "Dock"
            dockBtn.setTextColor(TX)
        }
    }

    /** Subscribing to /CoreNode/backing_up starts the robot's own docking; closing it cancels. */
    private fun toggleDock() {
        if (dockSub != null) { cancelDock(); toast("Docking cancelled"); return }
        val r = ros ?: run { toast("Not connected"); return }
        val t = topic("/CoreNode/backing_up") ?: run { toast("This robot has no docking topic"); return }
        joystick.release()
        pub?.stop()
        dockBtn.text = "Docking…"
        dockBtn.setTextColor(ACCENT)
        pool.execute {
            try {
                val s = r.subscribe(t)
                dockSub = s
                s.setTimeout(120_000)
                while (dockSub === s) {
                    val st = ByteBuffer.wrap(s.next()).order(ByteOrder.LITTLE_ENDIAN).int
                    val txt = when (st) {
                        1 -> "searching"; 2 -> "aligning"; 3 -> "backing in"
                        4 -> "docked"; 5 -> "failed"; 7 -> "cancelled"; 8 -> "searching"
                        else -> null
                    }
                    if (txt != null) ui.post { if (dockSub === s) dockBtn.text = "Dock: $txt" }
                    if (st == 4 || st == 5) {
                        ui.post { toast(if (st == 4) "Docked" else "Docking failed"); if (dockSub === s) cancelDock() }
                        break
                    }
                }
            } catch (e: Exception) {
                ui.post { if (dockSub != null) { toast("Docking stopped: ${e.message}"); cancelDock() } }
            }
        }
    }
}
