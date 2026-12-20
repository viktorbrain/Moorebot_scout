package hu.viktornagy.scout

import android.util.Xml
import org.xmlpull.v1.XmlPullParser
import java.io.BufferedInputStream
import java.io.Closeable
import java.io.EOFException
import java.io.IOException
import java.io.InputStream
import java.io.StringReader
import java.net.InetSocketAddress
import java.net.Socket
import java.net.URI
import java.nio.ByteBuffer
import java.nio.ByteOrder

/** Minimal HTTP helpers for XML-RPC over a raw socket. */
object Http {
    fun readLine(i: InputStream): String? {
        val sb = StringBuilder()
        while (true) {
            val c = i.read()
            if (c < 0) return if (sb.isEmpty()) null else sb.toString()
            if (c == '\n'.code) return sb.toString().trimEnd('\r')
            sb.append(c.toChar())
        }
    }

    /** Reads the start line and headers; returns Content-Length or -1. */
    fun readHeaders(i: InputStream): Int {
        var len = -1
        while (true) {
            val l = readLine(i) ?: break
            if (l.isEmpty()) break
            val idx = l.indexOf(':')
            if (idx > 0 && l.substring(0, idx).trim().equals("content-length", ignoreCase = true)) {
                len = l.substring(idx + 1).trim().toInt()
            }
        }
        return len
    }

    fun readN(i: InputStream, n: Int): ByteArray {
        val b = ByteArray(n)
        var o = 0
        while (o < n) {
            val r = i.read(b, o, n - o)
            if (r < 0) throw EOFException("connection closed")
            o += r
        }
        return b
    }
}

/** Tiny XML-RPC encoder/decoder (strings, ints, booleans, doubles, arrays, structs). */
object XmlRpc {
    private fun esc(s: String) = s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")

    fun enc(v: Any?): String = when (v) {
        null -> "<value><string></string></value>"
        is String -> "<value><string>${esc(v)}</string></value>"
        is Int -> "<value><i4>$v</i4></value>"
        is Boolean -> "<value><boolean>${if (v) 1 else 0}</boolean></value>"
        is Double -> "<value><double>$v</double></value>"
        is List<*> -> "<value><array><data>" + v.joinToString("") { enc(it) } + "</data></array></value>"
        else -> "<value><string>${esc(v.toString())}</string></value>"
    }

    fun request(method: String, params: List<Any?>): String =
        "<?xml version=\"1.0\"?><methodCall><methodName>$method</methodName><params>" +
            params.joinToString("") { "<param>${enc(it)}</param>" } + "</params></methodCall>"

    fun response(v: Any?): String =
        "<?xml version=\"1.0\"?><methodResponse><params><param>${enc(v)}</param></params></methodResponse>"

    /** Parser must be positioned on a <value> start tag; consumes through </value>. */
    fun readValue(p: XmlPullParser): Any? {
        val sb = StringBuilder()
        var ev = p.next()
        while (true) {
            when (ev) {
                XmlPullParser.TEXT -> sb.append(p.text)
                XmlPullParser.START_TAG -> {
                    val v = readTyped(p)
                    ev = p.next()
                    while (!(ev == XmlPullParser.END_TAG && p.name == "value")) ev = p.next()
                    return v
                }
                XmlPullParser.END_TAG -> return sb.toString()
                XmlPullParser.END_DOCUMENT -> throw IOException("truncated XML-RPC value")
            }
            ev = p.next()
        }
    }

    private fun readTyped(p: XmlPullParser): Any? {
        return when (p.name) {
            "string" -> p.nextText()
            "i4", "int" -> p.nextText().trim().toInt()
            "boolean" -> p.nextText().trim() == "1"
            "double" -> p.nextText().trim().toDouble()
            "array" -> {
                val list = ArrayList<Any?>()
                var ev = p.next()
                while (!(ev == XmlPullParser.END_TAG && p.name == "array")) {
                    if (ev == XmlPullParser.START_TAG && p.name == "value") list.add(readValue(p))
                    ev = p.next()
                }
                list
            }
            "struct" -> {
                val map = LinkedHashMap<String, Any?>()
                var name = ""
                var ev = p.next()
                while (!(ev == XmlPullParser.END_TAG && p.name == "struct")) {
                    if (ev == XmlPullParser.START_TAG && p.name == "name") name = p.nextText()
                    else if (ev == XmlPullParser.START_TAG && p.name == "value") map[name] = readValue(p)
                    ev = p.next()
                }
                map
            }
            else -> p.nextText()
        }
    }

    fun parseResponse(xml: String): Any? {
        val p = Xml.newPullParser()
        p.setInput(StringReader(xml))
        var fault = false
        var ev = p.eventType
        while (ev != XmlPullParser.END_DOCUMENT) {
            if (ev == XmlPullParser.START_TAG) {
                if (p.name == "fault") fault = true
                if (p.name == "value") {
                    val v = readValue(p)
                    if (fault) throw IOException("XML-RPC fault: $v")
                    return v
                }
            }
            ev = p.next()
        }
        throw IOException("empty XML-RPC response")
    }

    fun parseRequest(xml: String): Pair<String, List<Any?>> {
        val p = Xml.newPullParser()
        p.setInput(StringReader(xml))
        var method = ""
        val params = ArrayList<Any?>()
        var ev = p.eventType
        while (ev != XmlPullParser.END_DOCUMENT) {
            if (ev == XmlPullParser.START_TAG) {
                if (p.name == "methodName") method = p.nextText().trim()
                else if (p.name == "value") params.add(readValue(p))
            }
            ev = p.next()
        }
        return method to params
    }

    fun call(host: String, port: Int, method: String, params: List<Any?>, timeoutMs: Int = 4000): Any? {
        val body = request(method, params).toByteArray(Charsets.UTF_8)
        Socket().use { s ->
            s.connect(InetSocketAddress(host, port), timeoutMs)
            s.soTimeout = timeoutMs
            val out = s.getOutputStream()
            out.write(
                ("POST / HTTP/1.1\r\nHost: $host:$port\r\nUser-Agent: ScoutControl\r\n" +
                    "Content-Type: text/xml\r\nContent-Length: ${body.size}\r\nConnection: close\r\n\r\n").toByteArray()
            )
            out.write(body)
            out.flush()
            val inp = BufferedInputStream(s.getInputStream())
            val len = Http.readHeaders(inp)
            val resp = if (len >= 0) Http.readN(inp, len) else inp.readBytes()
            return parseResponse(String(resp, Charsets.UTF_8))
        }
    }
}

/** ROS1 TCPROS framing. */
object Tcpros {
    fun header(fields: Map<String, String>): ByteArray {
        val parts = fields.map { "${it.key}=${it.value}".toByteArray(Charsets.UTF_8) }
        val total = parts.sumOf { 4 + it.size }
        val bb = ByteBuffer.allocate(4 + total).order(ByteOrder.LITTLE_ENDIAN)
        bb.putInt(total)
        parts.forEach { bb.putInt(it.size); bb.put(it) }
        return bb.array()
    }

    fun readInt(i: InputStream): Int =
        ByteBuffer.wrap(Http.readN(i, 4)).order(ByteOrder.LITTLE_ENDIAN).int

    fun readHeader(i: InputStream): Map<String, String> {
        val n = readInt(i)
        if (n < 0 || n > 1_000_000) throw IOException("bad header size $n")
        val d = Http.readN(i, n)
        val bb = ByteBuffer.wrap(d).order(ByteOrder.LITTLE_ENDIAN)
        val m = LinkedHashMap<String, String>()
        var o = 0
        while (o + 4 <= n) {
            val l = bb.getInt(o)
            val kv = String(d, o + 4, l, Charsets.UTF_8)
            val e = kv.indexOf('=')
            if (e > 0) m[kv.substring(0, e)] = kv.substring(e + 1)
            o += 4 + l
        }
        return m
    }

    fun readMessage(i: InputStream): ByteArray {
        val n = readInt(i)
        if (n < 0 || n > 16_000_000) throw IOException("bad message size $n")
        return Http.readN(i, n)
    }
}

data class TopicInfo(val name: String, val type: String, val pubs: List<String>, val subs: List<String>)
data class SystemInfo(
    val masterUri: String,
    val nodes: List<String>,
    val topics: List<TopicInfo>,
    val services: List<String>
)

/** An open TCPROS subscription to one topic on the robot. */
class Subscription(private val socket: Socket, private val input: InputStream, val type: String) : Closeable {
    fun next(): ByteArray = Tcpros.readMessage(input)
    fun setTimeout(ms: Int) { socket.soTimeout = ms }
    override fun close() {
        try { socket.close() } catch (_: IOException) {}
    }
}

/** ROS1 client for one robot. All calls block: run them off the main thread. */
class Ros(val ip: String) {
    companion object {
        const val CALLER = "/scout_tablet"
        const val MASTER_PORT = 11311

        fun portOpen(ip: String, port: Int, timeoutMs: Int = 1200): Boolean = try {
            Socket().use { it.connect(InetSocketAddress(ip, port), timeoutMs) }
            true
        } catch (_: IOException) {
            false
        }
    }

    private fun master(method: String, vararg params: Any?): List<*> {
        val r = XmlRpc.call(ip, MASTER_PORT, method, listOf<Any?>(CALLER) + params.toList()) as List<*>
        if (r[0] as Int != 1) throw IOException("$method: ${r[1]}")
        return r
    }

    fun ping(): Long {
        val t = System.currentTimeMillis()
        master("getUri")
        return System.currentTimeMillis() - t
    }

    fun systemInfo(): SystemInfo {
        val st = master("getSystemState")[2] as List<*>
        val types = HashMap<String, String>()
        for (e in master("getTopicTypes")[2] as List<*>) {
            val x = e as List<*>
            types[x[0] as String] = x[1] as String
        }
        val uri = master("getUri")[2] as String
        val pubs = LinkedHashMap<String, MutableList<String>>()
        val subs = LinkedHashMap<String, MutableList<String>>()
        val nodes = sortedSetOf<String>()
        for (e in st[0] as List<*>) {
            val x = e as List<*>
            val ns = (x[1] as List<*>).map { it as String }
            pubs.getOrPut(x[0] as String) { mutableListOf() }.addAll(ns)
            nodes.addAll(ns)
        }
        for (e in st[1] as List<*>) {
            val x = e as List<*>
            val ns = (x[1] as List<*>).map { it as String }
            subs.getOrPut(x[0] as String) { mutableListOf() }.addAll(ns)
            nodes.addAll(ns)
        }
        val services = ArrayList<String>()
        for (e in st[2] as List<*>) {
            val x = e as List<*>
            services.add(x[0] as String)
            nodes.addAll((x[1] as List<*>).map { it as String })
        }
        val names = (pubs.keys + subs.keys).toSortedSet()
        val topics = names.map {
            TopicInfo(it, types[it] ?: "?", pubs[it] ?: emptyList(), subs[it] ?: emptyList())
        }
        return SystemInfo(uri, nodes.toList(), topics, services.sorted())
    }

    /** Calls a ROS service (persistent=0). Request/response are raw serialized bodies. */
    fun callService(service: String, request: ByteArray, timeoutMs: Int = 8000): ByteArray {
        val uri = master("lookupService", service)[2] as String
        val port = URI(uri).port
        Socket().use { s ->
            s.connect(InetSocketAddress(ip, port), 4000)
            s.soTimeout = timeoutMs
            val out = s.getOutputStream()
            out.write(Tcpros.header(mapOf("callerid" to CALLER, "service" to service, "md5sum" to "*", "persistent" to "0")))
            val inp = BufferedInputStream(s.getInputStream())
            val hdr = Tcpros.readHeader(inp)
            hdr["error"]?.let { throw IOException("robot refused: $it") }
            val bb = ByteBuffer.allocate(4 + request.size).order(ByteOrder.LITTLE_ENDIAN)
            bb.putInt(request.size)
            bb.put(request)
            out.write(bb.array())
            out.flush()
            val ok = inp.read()
            val body = Tcpros.readMessage(inp)
            if (ok != 1) throw IOException("$service failed: " + String(body, Charsets.UTF_8))
            return body
        }
    }

    /** Opens a subscription straight to the publishing node (all nodes run on the robot). */
    fun subscribe(topic: TopicInfo): Subscription {
        val node = topic.pubs.firstOrNull { it != CALLER } ?: throw IOException("nobody on the robot publishes ${topic.name}")
        val nodeUri = master("lookupNode", node)[2] as String
        val nodePort = URI(nodeUri).port
        val r = XmlRpc.call(ip, nodePort, "requestTopic", listOf(CALLER, topic.name, listOf(listOf("TCPROS")))) as List<*>
        if (r[0] as Int != 1) throw IOException("requestTopic: ${r[1]}")
        val port = (r[2] as List<*>)[2] as Int
        val s = Socket()
        try {
            s.connect(InetSocketAddress(ip, port), 4000)
            s.soTimeout = 8000
            s.tcpNoDelay = true
            s.getOutputStream().write(
                Tcpros.header(
                    mapOf(
                        "callerid" to CALLER, "topic" to topic.name, "type" to topic.type,
                        "md5sum" to "*", "tcp_nodelay" to "1"
                    )
                )
            )
            val inp = BufferedInputStream(s.getInputStream(), 65536)
            val hdr = Tcpros.readHeader(inp)
            hdr["error"]?.let { throw IOException("robot refused: $it") }
            return Subscription(s, inp, hdr["type"] ?: topic.type)
        } catch (e: IOException) {
            s.close()
            throw e
        }
    }
}

/** Turns raw message bytes into something readable. */
object Decode {
    data class Result(val value: String?, val jpeg: ByteArray?, val hex: String, val number: Double?)

    fun number(type: String, d: ByteArray): Double? {
        val bb = ByteBuffer.wrap(d).order(ByteOrder.LITTLE_ENDIAN)
        return try {
            when (type) {
                "std_msgs/Float32" -> bb.float.toDouble()
                "std_msgs/Float64" -> bb.double
                "std_msgs/Int32" -> bb.int.toDouble()
                "std_msgs/UInt32" -> (bb.int.toLong() and 0xffffffffL).toDouble()
                "std_msgs/Int16" -> bb.short.toDouble()
                "std_msgs/UInt16" -> (bb.short.toInt() and 0xffff).toDouble()
                "std_msgs/Int8" -> bb.get().toDouble()
                "std_msgs/UInt8" -> (bb.get().toInt() and 0xff).toDouble()
                else -> null
            }
        } catch (_: Exception) {
            null
        }
    }

    /** roller_eye/status: int32[] status */
    fun statusArray(d: ByteArray): IntArray {
        val bb = ByteBuffer.wrap(d).order(ByteOrder.LITTLE_ENDIAN)
        val n = bb.int
        if (n < 0 || n > (d.size - 4) / 4) return IntArray(0)
        return IntArray(n) { bb.int }
    }

    fun rosString(v: String): ByteArray {
        val b = v.toByteArray(Charsets.UTF_8)
        return ByteBuffer.allocate(4 + b.size).order(ByteOrder.LITTLE_ENDIAN).putInt(b.size).put(b).array()
    }

    /** wifi_scan_list response: wifi_info[] {string ssid, float32 quality, int32 signal, int32 noisy, float32 freq, int32 channel} */
    fun wifiList(d: ByteArray): List<Pair<String, Int>> {
        val bb = ByteBuffer.wrap(d).order(ByteOrder.LITTLE_ENDIAN)
        val n = bb.int
        val out = ArrayList<Pair<String, Int>>()
        repeat(n) {
            val l = bb.int
            val ssid = String(d, bb.position(), l, Charsets.UTF_8)
            bb.position(bb.position() + l)
            bb.float; val signal = bb.int; bb.int; bb.float; bb.int
            if (ssid.isNotBlank()) out.add(ssid to signal)
        }
        return out.distinctBy { it.first }
    }

    fun int32(value: Int): ByteArray = ByteBuffer.allocate(4).order(ByteOrder.LITTLE_ENDIAN).putInt(value).array()

    fun findJpeg(d: ByteArray): ByteArray? {
        var a = -1
        for (i in 0 until d.size - 2) {
            if (d[i] == 0xFF.toByte() && d[i + 1] == 0xD8.toByte() && d[i + 2] == 0xFF.toByte()) { a = i; break }
        }
        if (a < 0) return null
        for (i in d.size - 2 downTo a + 2) {
            if (d[i] == 0xFF.toByte() && d[i + 1] == 0xD9.toByte()) return d.copyOfRange(a, i + 2)
        }
        return null
    }

    fun hex(d: ByteArray, max: Int = 96): String =
        d.take(max).joinToString(" ") { String.format("%02x", it.toInt() and 0xff) }

    fun describe(type: String, d: ByteArray): Result {
        val bb = ByteBuffer.wrap(d).order(ByteOrder.LITTLE_ENDIAN)
        val num = number(type, d)
        var value: String? = num?.let { if (it == Math.floor(it) && Math.abs(it) < 1e12) it.toLong().toString() else String.format("%.3f", it) }
        try {
            when (type) {
                "std_msgs/Bool" -> value = (d.isNotEmpty() && d[0].toInt() != 0).toString()
                "std_msgs/String" -> {
                    val n = bb.int
                    value = "\"" + String(d, 4, minOf(n, d.size - 4), Charsets.UTF_8) + "\""
                }
                "roller_eye/status" -> value = "status " + statusArray(d).joinToString(", ", "[", "]")
                "geometry_msgs/Twist" -> if (d.size >= 48) {
                    val v = DoubleArray(6) { bb.getDouble(it * 8) }
                    value = String.format("fwd %.2f · side %.2f · turn %.2f", v[1], v[0], v[5])
                }
            }
        } catch (_: Exception) {
        }
        val jpeg = findJpeg(d)
        if (value == null && jpeg != null) value = "JPEG picture, ${jpeg.size / 1024} KB"
        if (value == null) {
            val runs = Regex("[\\x20-\\x7e]{4,}").findAll(String(d.copyOfRange(0, minOf(d.size, 20000)), Charsets.ISO_8859_1))
                .map { it.value }.take(4).toList()
            value = if (runs.isNotEmpty()) runs.joinToString(" | ") else "${d.size} bytes (binary)"
        }
        return Result(value, jpeg, hex(d), num)
    }
}
