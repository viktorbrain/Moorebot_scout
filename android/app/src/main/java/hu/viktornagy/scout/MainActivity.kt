package hu.viktornagy.scout

import android.app.Activity
import android.app.AlertDialog
import android.content.ClipData
import android.content.ClipboardManager
import android.content.Context
import android.content.SharedPreferences
import android.content.pm.ActivityInfo
import android.content.res.ColorStateList
import android.graphics.BitmapFactory
import android.graphics.Color
import android.graphics.Typeface
import android.graphics.drawable.GradientDrawable
import android.graphics.drawable.RippleDrawable
import android.os.Bundle
import android.os.Environment
import android.os.Handler
import android.os.Looper
import android.text.InputType
import android.view.Gravity
import android.view.View
import android.view.ViewGroup
import android.view.WindowManager
import android.widget.Button
import android.widget.EditText
import android.widget.FrameLayout
import android.widget.ImageView
import android.widget.LinearLayout
import android.widget.ScrollView
import android.widget.TextView
import android.widget.Toast
import java.io.File
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.net.Inet4Address
import java.net.NetworkInterface
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.concurrent.Executors
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicInteger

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

    private val ports = listOf(22 to "SSH", 11311 to "ROS master", 9090 to "rosbridge", 80 to "HTTP", 8080 to "HTTP alt", 554 to "RTSP video")
    private val speeds = doubleArrayOf(0.08, 0.15, 0.30)
    private val speedNames = listOf("Slow", "Normal", "Fast")

    private val ui = Handler(Looper.getMainLooper())
    private val pool = Executors.newCachedThreadPool()
    private val generation = AtomicInteger(0)
    private lateinit var prefs: SharedPreferences

    @Volatile private var ros: Ros? = null
    @Volatile private var info: SystemInfo? = null
    @Volatile private var pub: TwistPublisher? = null
    @Volatile private var isResumedNow = false
    @Volatile private var lastJpeg: ByteArray? = null
    private var speedIdx = 1
    private var yawTrim = 0.0   // rad/s added per 0.1 m/s of forward speed
    private var sideTrim = 0.0  // m/s sideways added per 0.1 m/s of forward speed
    private lateinit var yawTrimText: TextView
    private lateinit var sideTrimText: TextView
    private lateinit var ssidEdit: EditText
    private lateinit var wifiPassEdit: EditText
    private var inspected: TopicInfo? = null
    private var portState = ports.map { "?" }.toMutableList()

    // Views
    private lateinit var driveView: View
    private lateinit var diagView: View
    private lateinit var navDrive: Button
    private lateinit var navDiag: Button
    private lateinit var ipLabel: TextView
    private lateinit var statusChip: TextView
    private lateinit var batteryChip: TextView
    private lateinit var latencyChip: TextView
    private lateinit var cameraImage: ImageView
    private lateinit var cameraLabel: TextView
    private lateinit var telLin: TextView
    private lateinit var telTurn: TextView
    private lateinit var telOut: TextView
    private lateinit var telSafety: TextView
    private lateinit var joystick: Joystick
    private lateinit var nightBtn: Button
    private lateinit var dockBtn: Button
    private var nightOn = false
    @Volatile private var dockSub: Subscription? = null
    private val speedButtons = ArrayList<Button>()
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

    // ------------------------------------------------------------------ lifecycle
    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        prefs = getSharedPreferences("scout", Context.MODE_PRIVATE)
        yawTrim = prefs.getFloat("yawTrim", 0f).toDouble()
        sideTrim = prefs.getFloat("sideTrim", 0f).toDouble()
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        window.statusBarColor = BG
        window.navigationBarColor = BG
        requestedOrientation = if (phone) ActivityInfo.SCREEN_ORIENTATION_SENSOR_PORTRAIT else ActivityInfo.SCREEN_ORIENTATION_SENSOR_LANDSCAPE
        setContentView(buildRoot())
        pool.execute {
            try {
                pub = TwistPublisher { msg -> ui.post { telOut.text = msg } }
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
    }

    override fun onPause() {
        super.onPause()
        isResumedNow = false
        generation.incrementAndGet()
        if (::joystick.isInitialized) joystick.release()
        pub?.stop()
        cancelDock()
    }

    override fun onDestroy() {
        super.onDestroy()
        val p = pub
        pool.execute { p?.shutdown() }
        pool.shutdown()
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
        minHeight = dp(44)
        minWidth = 0
        minimumWidth = 0
        minimumHeight = dp(44)
        setPadding(dp(14), 0, dp(14), 0)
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
        setPadding(dp(14), dp(7), dp(14), dp(7))
    }

    private fun toast(s: String) = Toast.makeText(this, s, Toast.LENGTH_SHORT).show()

    private fun alive(g: Int) = isResumedNow && generation.get() == g

    // ------------------------------------------------------------------ layout
    /** Phones (smallest width < 600 dp) get a portrait, single-column layout. */
    private val phone by lazy { resources.configuration.smallestScreenWidthDp < 600 }
    private var diagScroll: ScrollView? = null
    private var inspPanel: View? = null

    private fun buildRoot(): View {
        val content = FrameLayout(this)
        driveView = buildDrive()
        diagView = buildDiag()
        content.addView(driveView, FrameLayout.LayoutParams(MATCH, MATCH))
        content.addView(diagView, FrameLayout.LayoutParams(MATCH, MATCH))

        if (phone) {
            val root = col().apply { setBackgroundColor(BG) }
            root.addView(content, lp(MATCH, 0, 1f))
            root.addView(View(this).apply { setBackgroundColor(LINE) }, lp(MATCH, dp(1)))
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

        val root = row().apply { setBackgroundColor(BG); gravity = Gravity.NO_GRAVITY }
        val rail = col(8).apply {
            setBackgroundColor(RAIL)
            gravity = Gravity.CENTER_HORIZONTAL
            setPadding(0, dp(20), 0, dp(20))
        }
        rail.addView(tv("S", 18f, RAIL, bold = true).apply {
            gravity = Gravity.CENTER
            background = rounded(ACCENT, 12)
        }, lp(dp(44), dp(44)).apply { bottomMargin = dp(18) })
        navDrive = btn("Drive", RAIL, MUTED, 13f) { showDrive(true) }
        navDiag = btn("Diagnose", RAIL, MUTED, 13f) { showDrive(false) }
        rail.addView(navDrive, lp(dp(76), dp(64)))
        rail.addView(navDiag, lp(dp(76), dp(64)))
        root.addView(rail, lp(dp(92), MATCH))
        root.addView(View(this).apply { setBackgroundColor(LINE) }, lp(dp(1), MATCH))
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
        if (!drive && ::joystick.isInitialized) joystick.release()
    }

    private fun buildDrive(): View {
        val pad = if (phone) 14 else 22
        val v = col(if (phone) 12 else 14).apply { setPadding(dp(pad), dp(if (phone) 12 else 18), dp(pad), dp(if (phone) 14 else 20)) }

        // header
        val header = row(12)
        val titles = col()
        titles.addView(tv("Scout", 20f, bold = true))
        ipLabel = tv("not connected", 12f, MUTED, mono = true)
        titles.addView(ipLabel)
        header.addView(titles, lp(0, WRAP, 1f))
        statusChip = chip("Not connected", BAD_BG, BAD)
        batteryChip = chip("Battery –")
        latencyChip = chip("– ms").apply { typeface = Typeface.MONOSPACE }
        if (phone) {
            header.addView(latencyChip)
            v.addView(header, lp(MATCH, WRAP))
            val chips = row(8)
            chips.addView(statusChip)
            chips.addView(batteryChip)
            v.addView(chips, lp(MATCH, WRAP))
        } else {
            header.addView(statusChip)
            header.addView(batteryChip)
            header.addView(latencyChip)
            v.addView(header, lp(MATCH, WRAP))
        }

        // camera
        val cam = FrameLayout(this).apply {
            background = rounded(Color.parseColor("#07090B"), 18, LINE)
            clipToOutline = true
        }
        cameraImage = ImageView(this).apply {
            scaleType = ImageView.ScaleType.FIT_CENTER
            contentDescription = "Robot camera"
        }
        cam.addView(cameraImage, FrameLayout.LayoutParams(MATCH, MATCH))
        cameraLabel = tv("Camera: connecting…", 12f, Color.parseColor("#C9CED6"), mono = true).apply {
            background = rounded(Color.parseColor("#B3000000"), 8)
            setPadding(dp(10), dp(5), dp(10), dp(5))
        }
        cam.addView(cameraLabel, FrameLayout.LayoutParams(WRAP, WRAP).apply { setMargins(dp(12), dp(12), dp(12), 0) })

        // telemetry: one row on tablets, 2 x 2 on phones
        val teleRows = if (phone) listOf(row(8), row(8)) else listOf(row(10))
        var cellIdx = 0
        fun cell(label: String, value: String): TextView {
            val c = col(2).apply {
                background = rounded(PANEL, 14, LINE)
                setPadding(dp(12), dp(8), dp(12), dp(8))
            }
            c.addView(tv(label, 11f, MUTED, bold = true))
            val t = tv(value, if (phone) 15f else 17f, bold = true, mono = true).apply { maxLines = 1 }
            c.addView(t)
            teleRows[if (phone) cellIdx / 2 else 0].addView(c, lp(0, WRAP, 1f))
            cellIdx++
            return t
        }
        telLin = cell("LINEAR m/s", "0.00")
        telTurn = cell("TURN rad/s", "0.00")
        telOut = cell("OUTPUT", "–")
        telSafety = cell("SAFETY", "Dead-man 0.4 s").apply { setTextColor(OK) }

        // controls
        val card = col(12).apply {
            background = rounded(PANEL, 18, LINE)
            setPadding(dp(16), dp(16), dp(16), dp(16))
            gravity = Gravity.CENTER_HORIZONTAL
        }
        val lab = row()
        lab.addView(tv("DRIVE", 12f, MUTED, bold = true), lp(0, WRAP, 1f))
        lab.addView(tv("hold to move", 12f, TX, mono = true))
        card.addView(lab, lp(MATCH, WRAP))
        joystick = Joystick(this, { x, y -> onJoystick(x, y) }, { onJoystickRelease() })
        val js = if (phone) minOf(260, resources.configuration.screenWidthDp - 80) else 200
        card.addView(joystick, lp(dp(js), dp(js)))
        val seg = row(6).apply {
            background = rounded(BG, 12)
            setPadding(dp(4), dp(4), dp(4), dp(4))
        }
        speedNames.forEachIndexed { i, n ->
            val b = btn(n, BG, TX) { speedIdx = i; paintSpeeds() }
            speedButtons.add(b)
            seg.addView(b, lp(0, dp(44), 1f))
        }
        paintSpeeds()
        card.addView(seg, lp(MATCH, WRAP))

        val photoBtn = btn("Photo", PANEL, TX) { savePhoto() }
        val recordBtn = btn("Record", PANEL, MUTED) { toast("Recording comes with the video stage") }
        nightBtn = btn("Night IR", PANEL, TX) { toggleNight() }
        dockBtn = btn("Dock", PANEL, TX) { toggleDock() }
        val stopBtn = btn("STOP", STOP, Color.WHITE, 22f) {
            joystick.release()
            pub?.stop()
            cancelDock()
            toast("Stopped")
        }

        if (phone) {
            // one scrolling column: camera, telemetry, joystick, actions, STOP
            val camH = ((resources.configuration.screenWidthDp - 2 * pad) * 9) / 16
            v.addView(cam, lp(MATCH, dp(camH)))
            teleRows.forEach { v.addView(it, lp(MATCH, WRAP)) }
            v.addView(card, lp(MATCH, WRAP))
            val actions = row(8)
            listOf(photoBtn, nightBtn, dockBtn, recordBtn).forEach { actions.addView(it, lp(0, dp(52), 1f)) }
            v.addView(actions, lp(MATCH, WRAP))
            v.addView(stopBtn, lp(MATCH, dp(68)))
            return ScrollView(this).apply { isFillViewport = true; addView(v) }
        }

        val body = row(16).apply { gravity = Gravity.NO_GRAVITY }
        val left = col(12)
        left.addView(cam, lp(MATCH, 0, 1f))
        left.addView(teleRows[0], lp(MATCH, WRAP))
        body.addView(left, lp(0, MATCH, 1f))

        val rightScroll = ScrollView(this).apply { isFillViewport = true; isVerticalScrollBarEnabled = false }
        val right = col(12)
        right.addView(card, lp(MATCH, WRAP))
        val g1 = row(10)
        g1.addView(photoBtn, lp(0, dp(60), 1f))
        g1.addView(recordBtn, lp(0, dp(60), 1f))
        right.addView(g1, lp(MATCH, WRAP))
        val g2 = row(10)
        g2.addView(nightBtn, lp(0, dp(60), 1f))
        g2.addView(dockBtn, lp(0, dp(60), 1f))
        right.addView(g2, lp(MATCH, WRAP))
        right.addView(View(this), lp(MATCH, 0, 1f))
        right.addView(stopBtn, lp(MATCH, dp(76)))
        rightScroll.addView(right, FrameLayout.LayoutParams(MATCH, WRAP))
        body.addView(rightScroll, lp(dp(300), MATCH))

        v.addView(body, lp(MATCH, 0, 1f))
        return v
    }

    private fun paintSpeeds() {
        speedButtons.forEachIndexed { i, b ->
            val on = i == speedIdx
            b.background = rounded(if (on) ACCENT else BG, 9)
            b.setTextColor(if (on) RAIL else Color.parseColor("#C9CED6"))
        }
    }

    private fun buildDiag(): View {
        val pad = if (phone) 14 else 22
        val v = col(12).apply { setPadding(dp(pad), dp(if (phone) 12 else 18), dp(pad), dp(if (phone) 14 else 20)) }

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
        if (phone) {
            v.addView(titles, lp(MATCH, WRAP))
            val r1 = row(8)
            r1.addView(ipEdit, lp(0, dp(48), 1f))
            r1.addView(runBtn, lp(WRAP, dp(48)))
            v.addView(r1, lp(MATCH, WRAP))
            v.addView(scanBtn, lp(MATCH, dp(48)))
        } else {
            val header = row(12)
            header.addView(titles, lp(0, WRAP, 1f))
            header.addView(tv("Robot IP", 13f, MUTED))
            header.addView(ipEdit, lp(dp(180), dp(44)))
            header.addView(scanBtn, lp(WRAP, dp(44)))
            header.addView(runBtn, lp(WRAP, dp(44)))
            v.addView(header, lp(MATCH, WRAP))
        }

        diagStatus = tv("Enter the robot's IP (see your router's device list) or tap Scan network.", 13f, MUTED)
        v.addView(diagStatus, lp(MATCH, WRAP))

        // ports: 6 in a row on tablets, 3 x 2 on phones
        val prows = if (phone) listOf(row(8), row(8)) else listOf(row(10))
        ports.forEachIndexed { i, (p, n) ->
            val c = tv("$p\n$n", if (phone) 12f else 13f, TX, mono = true).apply {
                background = rounded(PANEL, 14, LINE)
                setPadding(dp(10), dp(8), dp(10), dp(8))
            }
            portCells.add(c)
            prows[if (phone) i / 3 else 0].addView(c, lp(0, WRAP, 1f))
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
        if (phone) topics.addView(topicList, lp(MATCH, WRAP))
        else topics.addView(ScrollView(this).apply { addView(topicList) }, lp(MATCH, 0, 1f))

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
        inspValue = tv("–", 20f, bold = true, mono = true)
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

        if (phone) {
            // inspector first (Grab scrolls up to it), then topics, then tools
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

    // ------------------------------------------------------------------ tools: trim, wifi, self-test
    private fun buildTools(p: LinearLayout) {
        p.addView(View(this).apply { setBackgroundColor(LINE) }, lp(MATCH, dp(1)).apply { topMargin = dp(8) })
        p.addView(tv("DRIVE TRIM  (weak or dead wheel)", 12f, MUTED, bold = true))
        p.addView(tv("Drive forward slowly. If it curves, change Turn; if it drifts sideways, change Side. Applied in proportion to speed.", 12f, MUTED))
        fun trimRow(label: String, get: () -> Double, set: (Double) -> Unit): TextView {
            val r = row(8)
            r.addView(tv(label, 14f), lp(0, WRAP, 1f))
            val value = tv("", 14f, TX, bold = true, mono = true).apply { gravity = Gravity.CENTER }
            r.addView(btn("−", BTN, TX, 18f) { set(Math.round((get() - 0.05) * 100) / 100.0); paintTrim() }, lp(dp(48), dp(44)))
            r.addView(value, lp(dp(64), WRAP))
            r.addView(btn("+", BTN, TX, 18f) { set(Math.round((get() + 0.05) * 100) / 100.0); paintTrim() }, lp(dp(48), dp(44)))
            p.addView(r, lp(MATCH, WRAP))
            return value
        }
        yawTrimText = trimRow("Turn (left +)", { yawTrim }, { yawTrim = it })
        sideTrimText = trimRow("Side (left +)", { sideTrim }, { sideTrim = it })
        p.addView(btn("Reset trim", BTN, TX) { yawTrim = 0.0; sideTrim = 0.0; paintTrim() }, lp(MATCH, dp(44)))
        paintTrim()

        p.addView(View(this).apply { setBackgroundColor(LINE) }, lp(MATCH, dp(1)).apply { topMargin = dp(8) })
        p.addView(tv("HOME WI-FI", 12f, MUTED, bold = true))
        p.addView(tv("Moves the robot from its own hotspot onto your home network. Afterwards connect the tablet to home Wi-Fi and tap Scan network.", 12f, MUTED))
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

        p.addView(View(this).apply { setBackgroundColor(LINE) }, lp(MATCH, dp(1)).apply { topMargin = dp(8) })
        p.addView(tv("SELF-TEST", 12f, MUTED, bold = true))
        p.addView(btn("Run motor self-test", BTN, TX) { selfTest() }, lp(MATCH, dp(44)))
    }

    private fun paintTrim() {
        prefs.edit().putFloat("yawTrim", yawTrim.toFloat()).putFloat("sideTrim", sideTrim.toFloat()).apply()
        yawTrimText.text = String.format(Locale.US, "%+.2f", yawTrim)
        sideTrimText.text = String.format(Locale.US, "%+.2f", sideTrim)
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
                        ui.post { diagStatus.text = "Robot is joining $ssid. Connect the tablet to $ssid, wait ~1 min, then tap Scan network." }
                    } catch (e: Exception) {
                        // the hotspot often drops before the reply arrives
                        ui.post { diagStatus.text = "Sent to the robot (${e.message}). Connect the tablet to $ssid, wait ~1 min, then tap Scan network." }
                    }
                }
            }.show()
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
        ipLabel.text = "$ip · ROS master :${Ros.MASTER_PORT}"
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
                    setStatus(true, "Connected · local, no cloud")
                }
                val tt = twistTopic(si)
                try {
                    pub?.ensure(ip, tt)
                    ui.post { telOut.text = tt }
                } catch (e: Exception) {
                    ui.post { telOut.text = "drive error" ; toast("Drive setup failed: ${e.message}") }
                }
                ui.post { startLoops() }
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
        for (t in si.topics) {
            val r = row(8).apply { setPadding(dp(6), dp(6), dp(6), dp(6)) }
            val names = col()
            names.addView(tv(t.name, 13f, TX, bold = true, mono = true).apply { maxLines = 1 })
            names.addView(tv(t.type, 12f, MUTED, mono = true).apply { maxLines = 1 })
            r.addView(names, lp(0, WRAP, 1f))
            val pubs = t.pubs.count { it != Ros.CALLER }
            val pw = if (phone) 56 else 70
            val bw = if (phone) 72 else 84
            r.addView(tv("$pubs / ${t.subs.size}", 12f, Color.parseColor("#C9CED6"), mono = true), lp(dp(pw), WRAP))
            if (pubs > 0) r.addView(btn("Grab", BTN, TX, 12f) { grab(t) }, lp(dp(bw), dp(40)))
            else r.addView(View(this), lp(dp(bw), dp(40)))
            topicList.addView(r, lp(MATCH, WRAP))
            topicList.addView(View(this).apply { setBackgroundColor(LINE) }, lp(MATCH, dp(1)))
        }
    }

    private fun grab(t: TopicInfo) {
        val r = ros ?: return
        inspected = t
        inspName.text = t.name
        inspMeta.text = "${t.type} · from ${t.pubs.firstOrNull { it != Ros.CALLER } ?: "?"}"
        inspValue.text = "waiting for a message…"
        inspHex.text = ""
        inspImage.visibility = View.GONE
        if (phone) inspPanel?.let { p -> diagScroll?.smoothScrollTo(0, p.top) }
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

    private fun onJoystick(x: Float, y: Float) {
        val s = speeds[speedIdx]
        val lin = y * s
        val ang = -x * s * 4 + yawTrim * lin / 0.1
        val side = sideTrim * lin / 0.1
        pub?.drive(lin, ang, side)
        telLin.text = String.format(Locale.US, "%.2f", lin)
        telTurn.text = String.format(Locale.US, "%.2f", ang)
        if (pub?.subscribers?.isEmpty() != false) telSafety.apply { text = "robot not listening"; setTextColor(BAD) }
        else telSafety.apply { text = "Dead-man 0.4 s"; setTextColor(OK) }
    }

    private fun onJoystickRelease() {
        pub?.stop()
        telLin.text = "0.00"
        telTurn.text = "0.00"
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

    private fun startLoops() {
        val r = ros ?: return
        if (!isResumedNow) return
        val g = generation.incrementAndGet()
        pool.execute { pingLoop(r, g) }
        pool.execute { cameraLoop(r, g) }
        pool.execute { batteryLoop(r, g) }
    }

    private fun pingLoop(r: Ros, g: Int) {
        while (alive(g)) {
            try {
                val ms = r.ping()
                ui.post { latencyChip.text = "$ms ms"; setStatus(true, "Connected · local, no cloud") }
            } catch (e: Exception) {
                ui.post { latencyChip.text = "– ms"; setStatus(false, "Connection lost") }
            }
            try { Thread.sleep(3000) } catch (_: InterruptedException) { return }
        }
    }

    private fun cameraLoop(r: Ros, g: Int) {
        val si = info ?: return
        val t = si.topics.firstOrNull {
            val s = (it.name + " " + it.type).lowercase(Locale.US)
            (s.contains("jpg") || s.contains("jpeg") || s.contains("compressed")) && it.pubs.any { p -> p != Ros.CALLER }
        }
        if (t == null) {
            ui.post { cameraLabel.text = "No JPEG camera topic found: copy a Diagnose report for me" }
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
                        if (now - last < 80) continue
                        val j = Decode.findJpeg(d) ?: continue
                        val bmp = BitmapFactory.decodeByteArray(j, 0, j.size) ?: continue
                        last = now
                        lastJpeg = j
                        ui.post { cameraImage.setImageBitmap(bmp) }
                    }
                }
            } catch (e: Exception) {
                ui.post { cameraLabel.text = "Camera ${t.name}: ${e.message ?: "no frames"}, retrying" }
                try { Thread.sleep(2000) } catch (_: InterruptedException) { return }
            }
        }
    }

    private fun batteryLoop(r: Ros, g: Int) {
        val si = info ?: return
        val t = si.topics.firstOrNull { it.name == "/SensorNode/simple_battery_status" && it.pubs.isNotEmpty() } ?: return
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
                    nightBtn.text = if (turnOn) "Night IR: max" else "Night IR"
                    nightBtn.background = rounded(if (turnOn) Color.parseColor("#2A2410") else PANEL, 12)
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
        val t = info?.topics?.firstOrNull { it.name == "/CoreNode/backing_up" && it.pubs.isNotEmpty() }
            ?: run { toast("This robot has no docking topic"); return }
        joystick.release()
        pub?.stop()
        dockBtn.text = "Docking… (tap to cancel)"
        dockBtn.setTextColor(ACCENT)
        pool.execute {
            try {
                val s = r.subscribe(t)
                dockSub = s
                s.setTimeout(120_000)
                while (dockSub === s) {
                    val st = ByteBuffer.wrap(s.next()).order(ByteOrder.LITTLE_ENDIAN).int
                    val txt = when (st) {
                        1 -> "looking for the charger"; 2 -> "aligning"; 3 -> "backing in"
                        4 -> "docked"; 5 -> "failed"; 7 -> "cancelled"; 8 -> "searching again"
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
