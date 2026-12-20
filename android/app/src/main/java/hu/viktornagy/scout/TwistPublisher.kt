package hu.viktornagy.scout

import java.io.BufferedInputStream
import java.io.IOException
import java.net.DatagramSocket
import java.net.InetAddress
import java.net.ServerSocket
import java.net.Socket
import java.nio.ByteBuffer
import java.nio.ByteOrder
import kotlin.concurrent.thread

/**
 * Publishes geometry_msgs/Twist to the robot as a ROS1 node.
 * The robot's subscriber connects back to this tablet, so the tablet runs a tiny
 * XML-RPC server and a TCPROS server. Safety: every drive() command lasts only
 * 0.4 s; after that zeros are sent for 1 s, then nothing.
 */
class TwistPublisher(private val log: (String) -> Unit) {
    companion object {
        const val TYPE = "geometry_msgs/Twist"
        const val MD5 = "9f195f881246fdfa2798d1d3eebca84a"
        const val DEF = "geometry_msgs/Vector3 linear\ngeometry_msgs/Vector3 angular\n" +
            "================================================================================\n" +
            "MSG: geometry_msgs/Vector3\nfloat64 x\nfloat64 y\nfloat64 z\n"
        const val HOLD_MS = 400L

        fun localIpTowards(ip: String): String = DatagramSocket().use {
            it.connect(InetAddress.getByName(ip), Ros.MASTER_PORT)
            it.localAddress.hostAddress ?: "0.0.0.0"
        }
    }

    private val lock = Any()
    @Volatile var ip: String? = null
        private set
    @Volatile var topic: String? = null
        private set
    @Volatile private var myIp = "0.0.0.0"
    @Volatile private var running = true
    private val conns = ArrayList<Pair<Socket, String>>()
    private var lin = 0.0
    private var ang = 0.0
    private var side = 0.0
    private var until = 0L
    private var zeroUntil = 0L

    private val tcp = ServerSocket(0)
    private val xml = ServerSocket(0)

    init {
        thread(isDaemon = true, name = "twist-xmlrpc") { acceptXml() }
        thread(isDaemon = true, name = "twist-tcpros") { acceptTcp() }
        thread(isDaemon = true, name = "twist-send") { sendLoop() }
    }

    private fun api() = "http://$myIp:${xml.localPort}/"

    val subscribers: List<String> get() = synchronized(lock) { conns.map { it.second } }

    private fun acceptXml() {
        while (running) {
            val c = try { xml.accept() } catch (_: IOException) { return }
            thread(isDaemon = true) { handleXml(c) }
        }
    }

    private fun handleXml(c: Socket) {
        try {
            c.use {
                c.soTimeout = 5000
                val i = BufferedInputStream(c.getInputStream())
                val len = Http.readHeaders(i)
                val body = String(Http.readN(i, maxOf(len, 0)), Charsets.UTF_8)
                val (method, _) = XmlRpc.parseRequest(body)
                val empty = emptyList<Any?>()
                val result: Any? = when (method) {
                    "requestTopic" -> listOf(1, "ready", listOf("TCPROS", myIp, tcp.localPort))
                    "getPid" -> listOf(1, "", android.os.Process.myPid())
                    "getPublications" -> listOf(1, "", topic?.let { listOf(listOf(it, TYPE)) } ?: empty)
                    "getSubscriptions", "getBusInfo" -> listOf(1, "", empty)
                    "getBusStats" -> listOf(1, "", listOf(empty, empty, empty))
                    "getMasterUri" -> listOf(1, "", "http://$ip:${Ros.MASTER_PORT}/")
                    else -> listOf(1, "", 0)
                }
                val out = XmlRpc.response(result).toByteArray(Charsets.UTF_8)
                val os = c.getOutputStream()
                os.write(
                    ("HTTP/1.1 200 OK\r\nContent-Type: text/xml\r\nContent-Length: ${out.size}\r\n" +
                        "Connection: close\r\n\r\n").toByteArray()
                )
                os.write(out)
                os.flush()
            }
        } catch (_: Exception) {
        }
    }

    private fun acceptTcp() {
        while (running) {
            val c = try { tcp.accept() } catch (_: IOException) { return }
            try {
                c.soTimeout = 5000
                val h = Tcpros.readHeader(BufferedInputStream(c.getInputStream()))
                c.getOutputStream().write(
                    Tcpros.header(
                        mapOf(
                            "callerid" to Ros.CALLER, "topic" to (topic ?: h["topic"] ?: ""),
                            "type" to TYPE, "md5sum" to MD5, "message_definition" to DEF, "latching" to "0"
                        )
                    )
                )
                c.tcpNoDelay = true
                val who = h["callerid"] ?: "?"
                synchronized(lock) { conns.add(c to who) }
                log("Robot node $who is listening for drive commands")
            } catch (_: Exception) {
                try { c.close() } catch (_: IOException) {}
            }
        }
    }

    /** Registers with the robot's master. Blocking: call off the main thread. */
    fun ensure(robotIp: String, twistTopic: String) {
        if (robotIp == ip && twistTopic == topic) return
        val oldIp = ip
        val oldTopic = topic
        synchronized(lock) {
            conns.forEach { try { it.first.close() } catch (_: IOException) {} }
            conns.clear()
        }
        if (oldIp != null && oldTopic != null) {
            try { XmlRpc.call(oldIp, Ros.MASTER_PORT, "unregisterPublisher", listOf(Ros.CALLER, oldTopic, api())) } catch (_: Exception) {}
        }
        myIp = localIpTowards(robotIp)
        val r = XmlRpc.call(robotIp, Ros.MASTER_PORT, "registerPublisher", listOf(Ros.CALLER, twistTopic, TYPE, api())) as List<*>
        if (r[0] as Int != 1) throw IOException("registerPublisher: ${r[1]}")
        ip = robotIp
        topic = twistTopic
    }

    /** forward m/s, turn rad/s (+ left), side m/s. */
    fun drive(linear: Double, angular: Double, lateral: Double = 0.0) {
        synchronized(lock) {
            lin = linear
            ang = angular
            side = lateral
            until = System.currentTimeMillis() + HOLD_MS
            zeroUntil = until + 1000
        }
    }

    fun stop() {
        synchronized(lock) {
            lin = 0.0
            ang = 0.0
            until = 0
            zeroUntil = System.currentTimeMillis() + 1000
        }
    }

    private fun sendLoop() {
        val bb = ByteBuffer.allocate(52).order(ByteOrder.LITTLE_ENDIAN)
        while (running) {
            try { Thread.sleep(100) } catch (_: InterruptedException) { return }
            synchronized(lock) {
                val now = System.currentTimeMillis()
                val send = now < zeroUntil
                if (send && conns.isNotEmpty()) {
                    val moving = now < until
                    bb.clear()
                    bb.putInt(48)
                    // Scout convention: linear.y = forward, linear.x = sideways
                    bb.putDouble(if (moving) side else 0.0); bb.putDouble(if (moving) lin else 0.0); bb.putDouble(0.0)
                    bb.putDouble(0.0); bb.putDouble(0.0); bb.putDouble(if (moving) ang else 0.0)
                    val pkt = bb.array()
                    val dead = ArrayList<Pair<Socket, String>>()
                    for (c in conns) {
                        try { c.first.getOutputStream().write(pkt) } catch (_: IOException) { dead.add(c) }
                    }
                    dead.forEach { try { it.first.close() } catch (_: IOException) {} }
                    conns.removeAll(dead.toSet())
                }
            }
        }
    }

    /** Blocking: call off the main thread. */
    fun shutdown() {
        stop()
        running = false
        val i = ip
        val t = topic
        if (i != null && t != null) {
            try { XmlRpc.call(i, Ros.MASTER_PORT, "unregisterPublisher", listOf(Ros.CALLER, t, api())) } catch (_: Exception) {}
        }
        try { tcp.close() } catch (_: IOException) {}
        try { xml.close() } catch (_: IOException) {}
        synchronized(lock) { conns.forEach { try { it.first.close() } catch (_: IOException) {} } }
    }
}
