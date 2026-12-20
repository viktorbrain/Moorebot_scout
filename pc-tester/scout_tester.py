#!/usr/bin/env python3
"""
Scout Tester - local test tool for the Moorebot Scout (no cloud, no login).

Run on a PC on the same Wi-Fi as the robot:
    python scout_tester.py            (then open http://<PC-IP>:8000 on your phone)
    python scout_tester.py --port 8000 --ip 192.168.1.50

Pure Python 3 standard library - nothing to install.

What it does:
  * checks which ports the robot answers on (SSH 22, ROS master 11311, rosbridge 9090, ...)
  * talks to the robot's ROS1 master: lists nodes, topics, message types
  * grabs one message from any topic (shows text / numbers / hex, or a picture if it holds a JPEG)
  * drive test: publishes geometry_msgs/Twist (e.g. /cmd_vel) with a dead-man timeout
"""
import argparse
import base64
import json
import re
import socket
import struct
import threading
import time
import xmlrpc.client
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from socketserver import ThreadingMixIn
from urllib.parse import parse_qs, urlparse
from xmlrpc.server import SimpleXMLRPCRequestHandler, SimpleXMLRPCServer

CALLER_ID = "/scout_tester"
TWIST_MD5 = "9f195f881246fdfa2798d1d3eebca84a"
TWIST_TYPE = "geometry_msgs/Twist"
TWIST_DEF = "geometry_msgs/Vector3 linear\ngeometry_msgs/Vector3 angular\n" \
            "================================================================================\n" \
            "MSG: geometry_msgs/Vector3\nfloat64 x\nfloat64 y\nfloat64 z\n"
CHECK_PORTS = {22: "SSH", 11311: "ROS master", 9090: "rosbridge (WebSocket)",
               80: "HTTP", 8080: "HTTP alt", 554: "RTSP video"}


# ---------------------------------------------------------------- helpers
class TimeoutTransport(xmlrpc.client.Transport):
    def __init__(self, timeout=4.0):
        super().__init__()
        self._timeout = timeout

    def make_connection(self, host):
        conn = super().make_connection(host)
        conn.timeout = self._timeout
        return conn


def rpc(uri, timeout=4.0):
    return xmlrpc.client.ServerProxy(uri, transport=TimeoutTransport(timeout), allow_none=True)


def on_robot(uri, robot_ip):
    """Node URIs often say 'localhost' or a hostname; every node lives on the robot."""
    p = urlparse(uri)
    return f"{p.scheme or 'http'}://{robot_ip}:{p.port}/"


def master(ip):
    return rpc(f"http://{ip}:11311/")


def port_open(ip, port, timeout=1.2):
    try:
        with socket.create_connection((ip, port), timeout=timeout):
            return True
    except OSError:
        return False


def local_ip_towards(ip):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((ip, 11311))
        return s.getsockname()[0]
    finally:
        s.close()


def encode_header(fields):
    body = b""
    for k, v in fields.items():
        f = f"{k}={v}".encode()
        body += struct.pack("<I", len(f)) + f
    return struct.pack("<I", len(body)) + body


def recv_exact(sock, n):
    buf = b""
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("connection closed by robot")
        buf += chunk
    return buf


def read_header(sock):
    (n,) = struct.unpack("<I", recv_exact(sock, 4))
    data = recv_exact(sock, n)
    fields, i = {}, 0
    while i < len(data):
        (ln,) = struct.unpack("<I", data[i:i + 4])
        kv = data[i + 4:i + 4 + ln].decode(errors="replace")
        k, _, v = kv.partition("=")
        fields[k] = v
        i += 4 + ln
    return fields


# ---------------------------------------------------------------- ROS master queries
def check(ip):
    out = {"ip": ip, "ports": [], "master": {"ok": False}}
    res = {}

    def probe(p):
        res[p] = port_open(ip, p)
    ts = [threading.Thread(target=probe, args=(p,)) for p in CHECK_PORTS]
    [t.start() for t in ts]
    [t.join() for t in ts]
    out["ports"] = [{"port": p, "name": n, "open": res[p]} for p, n in CHECK_PORTS.items()]
    if not res.get(11311):
        out["master"]["error"] = "Port 11311 closed - ROS master not reachable"
        return out
    try:
        m = master(ip)
        code, msg, state = m.getSystemState(CALLER_ID)
        _, _, types = m.getTopicTypes(CALLER_ID)
        type_of = dict(types)
        pubs, subs, srvs = state
        topics = {}
        nodes = set()
        for t, ns in pubs:
            topics.setdefault(t, {"name": t, "pubs": [], "subs": []})["pubs"] = ns
            nodes.update(ns)
        for t, ns in subs:
            topics.setdefault(t, {"name": t, "pubs": [], "subs": []})["subs"] = ns
            nodes.update(ns)
        for t in topics.values():
            t["type"] = type_of.get(t["name"], "?")
        for _, ns in srvs:
            nodes.update(ns)
        out["master"] = {"ok": True, "uri": m.getUri(CALLER_ID)[2]}
        out["nodes"] = sorted(nodes)
        out["topics"] = sorted(topics.values(), key=lambda t: t["name"])
        out["services"] = sorted(s for s, _ in srvs)
    except Exception as e:  # noqa
        out["master"] = {"ok": False, "error": f"{type(e).__name__}: {e}"}
    return out


def grab(ip, topic, timeout=6.0):
    m = master(ip)
    _, _, state = m.getSystemState(CALLER_ID)
    pubs = dict((t, ns) for t, ns in state[0])
    others = [n for n in pubs.get(topic, []) if n != CALLER_ID]
    if not others:
        return {"error": "nobody on the robot publishes this topic"}
    ttype = dict(m.getTopicTypes(CALLER_ID)[2]).get(topic, "*")
    node = others[0]
    code, msg, uri = m.lookupNode(CALLER_ID, node)
    if code != 1:
        return {"error": f"lookupNode failed: {msg}"}
    code, msg, proto = rpc(on_robot(uri, ip)).requestTopic(CALLER_ID, topic, [["TCPROS"]])
    if code != 1 or not proto:
        return {"error": f"requestTopic failed: {msg}"}
    port = int(proto[2])
    with socket.create_connection((ip, port), timeout=timeout) as s:
        s.settimeout(timeout)
        s.sendall(encode_header({"callerid": CALLER_ID, "topic": topic, "type": ttype,
                                 "md5sum": "*", "tcp_nodelay": "1"}))
        hdr = read_header(s)
        if "error" in hdr:
            return {"error": "robot refused: " + hdr["error"]}
        (n,) = struct.unpack("<I", recv_exact(s, 4))
        if n > 8_000_000:
            return {"error": f"message too large ({n} bytes)"}
        data = recv_exact(s, n)
    return describe(data, hdr.get("type", ttype), node)


def describe(data, ttype, node):
    r = {"type": ttype, "node": node, "bytes": len(data), "hex": data[:96].hex(" ")}
    simple = {
        "std_msgs/Float32": "<f", "std_msgs/Float64": "<d", "std_msgs/Int32": "<i",
        "std_msgs/UInt32": "<I", "std_msgs/Int8": "<b", "std_msgs/UInt8": "<B",
        "std_msgs/Int16": "<h", "std_msgs/UInt16": "<H", "std_msgs/Bool": "<?",
    }
    try:
        if ttype in simple:
            r["value"] = struct.unpack(simple[ttype], data[:struct.calcsize(simple[ttype])])[0]
        elif ttype == "std_msgs/String":
            (ln,) = struct.unpack("<I", data[:4])
            r["value"] = data[4:4 + ln].decode(errors="replace")
        elif ttype == "geometry_msgs/Twist" and len(data) >= 48:
            r["value"] = dict(zip(["lin.x", "lin.y", "lin.z", "ang.x", "ang.y", "ang.z"],
                                  struct.unpack("<6d", data[:48])))
    except Exception:
        pass
    a = data.find(b"\xff\xd8\xff")
    if a >= 0:
        b = data.rfind(b"\xff\xd9")
        if b > a:
            r["jpeg"] = base64.b64encode(data[a:b + 2]).decode()
    texts = re.findall(rb"[\x20-\x7e]{4,}", data[:20000])
    if texts:
        r["strings"] = [t.decode() for t in texts[:20]]
    return r


# ---------------------------------------------------------------- Twist publisher (drive test)
class QuietXMLRPC(ThreadingMixIn, SimpleXMLRPCServer):
    daemon_threads = True


class QuietHandler(SimpleXMLRPCRequestHandler):
    def log_message(self, *a):
        pass


class TwistPublisher:
    def __init__(self):
        self.lock = threading.Lock()
        self.ip = None
        self.topic = None
        self.my_ip = None
        self.conns = []
        self.vel = (0.0, 0.0)
        self.until = 0.0
        self.zero_until = 0.0
        self.tcp = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.tcp.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.tcp.bind(("0.0.0.0", 0))
        self.tcp.listen(8)
        self.tcp_port = self.tcp.getsockname()[1]
        self.xs = QuietXMLRPC(("0.0.0.0", 0), requestHandler=QuietHandler,
                              logRequests=False, allow_none=True)
        self.xs.register_function(self._request_topic, "requestTopic")
        self.xs.register_function(lambda c: [1, "", 0], "getPid")
        self.xs.register_function(lambda c, t, p: [1, "", 0], "publisherUpdate")
        self.xs.register_function(lambda c, k, v: [1, "", 0], "paramUpdate")
        self.xs.register_function(lambda c, m="": [1, "", 0], "shutdown")
        self.xs.register_function(lambda c: [1, "", [[], [], []]], "getBusStats")
        self.xs.register_function(lambda c: [1, "", []], "getBusInfo")
        self.xs.register_function(lambda c: [1, "", f"http://{self.ip}:11311/"], "getMasterUri")
        self.xs.register_function(lambda c: [1, "", [[self.topic, TWIST_TYPE]] if self.topic else []],
                                  "getPublications")
        self.xs.register_function(lambda c: [1, "", []], "getSubscriptions")
        self.xml_port = self.xs.server_address[1]
        threading.Thread(target=self.xs.serve_forever, daemon=True).start()
        threading.Thread(target=self._accept_loop, daemon=True).start()
        threading.Thread(target=self._send_loop, daemon=True).start()

    def api_uri(self):
        return f"http://{self.my_ip}:{self.xml_port}/"

    def _request_topic(self, caller, topic, protocols):
        return [1, "ready", ["TCPROS", self.my_ip, self.tcp_port]]

    def _accept_loop(self):
        while True:
            c, addr = self.tcp.accept()
            try:
                c.settimeout(5)
                hdr = read_header(c)
                c.sendall(encode_header({"callerid": CALLER_ID, "topic": self.topic or hdr.get("topic", ""),
                                         "type": TWIST_TYPE, "md5sum": TWIST_MD5,
                                         "message_definition": TWIST_DEF, "latching": "0"}))
                c.settimeout(2)
                c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                with self.lock:
                    self.conns.append({"sock": c, "who": hdr.get("callerid", str(addr))})
            except Exception:
                c.close()

    def ensure(self, ip, topic):
        with self.lock:
            if self.ip == ip and self.topic == topic:
                return
            old = (self.ip, self.topic)
            for c in self.conns:
                c["sock"].close()
            self.conns = []
        if old[0] and old[1]:
            try:
                master(old[0]).unregisterPublisher(CALLER_ID, old[1], self.api_uri())
            except Exception:
                pass
        self.ip, self.topic = ip, topic
        self.my_ip = local_ip_towards(ip)
        code, msg, subs = master(ip).registerPublisher(CALLER_ID, topic, TWIST_TYPE, self.api_uri())
        if code != 1:
            raise RuntimeError(f"registerPublisher failed: {msg}")
        # give the robot's subscriber a moment to connect back to us
        for _ in range(30):
            with self.lock:
                if self.conns or not subs:
                    break
            time.sleep(0.1)

    def drive(self, ip, topic, lin, ang, dur):
        self.ensure(ip, topic)
        with self.lock:
            self.vel = (float(lin), float(ang))
            self.until = time.time() + max(0.05, min(float(dur), 3.0))
            self.zero_until = self.until + 1.0
            return [c["who"] for c in self.conns]

    def stop(self):
        with self.lock:
            self.vel = (0.0, 0.0)
            self.until = 0
            self.zero_until = time.time() + 1.0

    def _send_loop(self):
        while True:
            time.sleep(0.1)
            now = time.time()
            with self.lock:
                if now < self.until:
                    lin, ang = self.vel
                elif now < self.zero_until:
                    lin, ang = 0.0, 0.0
                else:
                    continue
                msg = struct.pack("<6d", 0, lin, 0, 0, 0, ang)  # Scout: linear.y = forward
                pkt = struct.pack("<I", len(msg)) + msg
                alive = []
                for c in self.conns:
                    try:
                        c["sock"].sendall(pkt)
                        alive.append(c)
                    except OSError:
                        c["sock"].close()
                self.conns = alive


PUB = None


# ---------------------------------------------------------------- web server
class Web(BaseHTTPRequestHandler):
    def log_message(self, fmt, *a):
        pass

    def _json(self, obj, code=200):
        b = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(b)))
        self.end_headers()
        self.wfile.write(b)

    def do_GET(self):
        u = urlparse(self.path)
        q = {k: v[0] for k, v in parse_qs(u.query).items()}
        try:
            if u.path == "/":
                b = PAGE.replace("__DEFAULT_IP__", DEFAULT_IP).encode()
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(b)))
                self.end_headers()
                self.wfile.write(b)
            elif u.path == "/manifest.json":
                self._json({"name": "Scout Tester", "short_name": "Scout", "start_url": "/",
                            "display": "standalone", "background_color": "#0f1115",
                            "theme_color": "#0f1115"})
            elif u.path == "/api/check":
                self._json(check(q["ip"]))
            elif u.path == "/api/grab":
                self._json(grab(q["ip"], q["topic"]))
            else:
                self.send_error(404)
        except Exception as e:  # noqa
            self._json({"error": f"{type(e).__name__}: {e}"}, 200)

    def do_POST(self):
        n = int(self.headers.get("Content-Length", 0))
        body = json.loads(self.rfile.read(n) or b"{}")
        try:
            if self.path == "/api/drive":
                who = PUB.drive(body["ip"], body["topic"], body.get("lin", 0), body.get("ang", 0),
                                body.get("dur", 0.4))
                self._json({"ok": True, "subscribers": who})
            elif self.path == "/api/stop":
                PUB.stop()
                self._json({"ok": True})
            else:
                self.send_error(404)
        except Exception as e:  # noqa
            self._json({"ok": False, "error": f"{type(e).__name__}: {e}"})


PAGE = r"""<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover">
<meta name="theme-color" content="#0f1115"><link rel="manifest" href="/manifest.json">
<title>Scout Tester</title><style>
:root{--bg:#0f1115;--card:#181b22;--line:#262a33;--tx:#e8eaf0;--mu:#8b92a3;--ok:#3ecf8e;--bad:#ff6b6b;--ac:#6ea8ff}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--tx);font:15px/1.45 system-ui,-apple-system,Segoe UI,Roboto,sans-serif;padding:14px 14px 40px;max-width:760px;margin:auto}
h1{font-size:20px;margin:4px 0 12px}h2{font-size:14px;text-transform:uppercase;letter-spacing:.06em;color:var(--mu);margin:0 0 10px}
.card{background:var(--card);border:1px solid var(--line);border-radius:14px;padding:14px;margin-bottom:12px}
input,select{background:#0c0e12;color:var(--tx);border:1px solid var(--line);border-radius:10px;padding:10px;font-size:16px;width:100%}
button{background:var(--ac);color:#08101f;border:0;border-radius:10px;padding:10px 14px;font-weight:600;font-size:15px;cursor:pointer}
button.sec{background:#2a2f3a;color:var(--tx)}button:disabled{opacity:.5}
.row{display:flex;gap:8px;align-items:center}.row>*{flex:1}.row>button{flex:0 0 auto}
.pill{display:inline-block;padding:2px 8px;border-radius:99px;font-size:12px;font-weight:600}
.ok{background:#12352a;color:var(--ok)}.bad{background:#3a1818;color:var(--bad)}
.mu{color:var(--mu);font-size:13px}table{width:100%;border-collapse:collapse;font-size:13px}
td{padding:7px 4px;border-top:1px solid var(--line);vertical-align:top;word-break:break-all}
td button{padding:5px 9px;font-size:12px}
pre{white-space:pre-wrap;word-break:break-all;font-size:12px;background:#0c0e12;padding:10px;border-radius:10px;max-height:260px;overflow:auto}
.pad{display:grid;grid-template-columns:repeat(3,72px);grid-template-rows:repeat(3,72px);gap:8px;justify-content:center;margin:12px 0;user-select:none;-webkit-user-select:none;touch-action:none}
.pad button{font-size:26px;border-radius:16px}.pad .stop{background:var(--bad);color:#fff;font-size:14px}
img{max-width:100%;border-radius:10px;margin-top:8px}
</style></head><body>
<h1>Scout Tester</h1>
<div class="card"><h2>Robot</h2>
<div class="row"><input id="ip" inputmode="decimal" placeholder="Robot IP, e.g. 192.168.1.50"><button onclick="runCheck()">Test</button></div>
<div class="mu" style="margin-top:6px">Find the IP in your router's device list. Phone, PC and robot must be on the same Wi-Fi.</div></div>
<div id="out"></div>
<div class="card" id="drive" style="display:none"><h2>Drive test</h2>
<div class="row"><select id="dtopic"></select></div>
<div class="row" style="margin-top:8px"><span class="mu" style="flex:0 0 auto">Speed</span><input id="spd" type="range" min="0.05" max="0.4" step="0.05" value="0.15"><span id="spdv" class="mu" style="flex:0 0 auto">0.15</span></div>
<div class="pad">
<span></span><button data-l="1" data-a="0">▲</button><span></span>
<button data-l="0" data-a="1">◀</button><button class="stop" onclick="stopNow()">STOP</button><button data-l="0" data-a="-1">▶</button>
<span></span><button data-l="-1" data-a="0">▼</button><span></span></div>
<div class="mu" id="dstat">Hold an arrow. The robot stops by itself if you let go or the connection drops.</div></div>
<div class="card" id="grab" style="display:none"><h2>Message</h2><div id="gout"></div></div>
<script>
const $=s=>document.querySelector(s);let IP='';
$('#ip').value=localStorage.getItem('scoutip')||'__DEFAULT_IP__';
$('#spd').oninput=e=>$('#spdv').textContent=e.target.value;
const esc=s=>String(s).replace(/[&<>]/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;'}[c]));
async function runCheck(){IP=$('#ip').value.trim();if(!IP)return;localStorage.setItem('scoutip',IP);
 $('#out').innerHTML='<div class="card mu">Testing '+esc(IP)+' …</div>';
 let r;try{r=await (await fetch('/api/check?ip='+encodeURIComponent(IP))).json()}catch(e){$('#out').innerHTML='<div class="card bad">'+e+'</div>';return}
 if(r.error){$('#out').innerHTML='<div class="card"><span class="pill bad">error</span> '+esc(r.error)+'</div>';return}
 let h='<div class="card"><h2>Ports</h2><table>'+r.ports.map(p=>`<tr><td>${p.port}</td><td>${p.name}</td><td><span class="pill ${p.open?'ok':'bad'}">${p.open?'open':'closed'}</span></td></tr>`).join('')+'</table></div>';
 const m=r.master;h+='<div class="card"><h2>ROS master</h2>'+(m.ok?`<span class="pill ok">connected</span> <span class="mu">${esc(m.uri)}</span><p class="mu">${r.nodes.length} nodes · ${r.topics.length} topics · ${r.services.length} services</p><details><summary class="mu">Nodes</summary><pre>${esc(r.nodes.join('\n'))}</pre></details><details><summary class="mu">Services</summary><pre>${esc(r.services.join('\n'))}</pre></details>`:`<span class="pill bad">not connected</span><p class="mu">${esc(m.error||'')}</p>`)+'</div>';
 if(m.ok){h+='<div class="card"><h2>Topics</h2><table>'+r.topics.map(t=>`<tr><td><b>${esc(t.name)}</b><div class="mu">${esc(t.type)} · ${t.pubs.length} pub / ${t.subs.length} sub</div></td><td style="width:60px">${t.pubs.length?`<button class="sec" onclick="grab('${esc(t.name)}')">Grab</button>`:''}</td></tr>`).join('')+'</table></div>';
  const tw=r.topics.filter(t=>t.type==='geometry_msgs/Twist'&&t.subs.length);
  if(tw.length){$('#dtopic').innerHTML=tw.map(t=>`<option ${t.name==='/cmd_vel'?'selected':''}>${esc(t.name)}</option>`).join('');$('#drive').style.display=''}else $('#drive').style.display='none'}
 $('#out').innerHTML=h}
async function grab(t){$('#grab').style.display='';$('#gout').innerHTML='<span class="mu">Waiting for one message on '+esc(t)+' …</span>';$('#grab').scrollIntoView({behavior:'smooth'});
 let r=await (await fetch('/api/grab?ip='+encodeURIComponent(IP)+'&topic='+encodeURIComponent(t))).json();
 if(r.error){$('#gout').innerHTML='<b>'+esc(t)+'</b><br><span class="pill bad">error</span> '+esc(r.error);return}
 $('#gout').innerHTML=`<b>${esc(t)}</b><div class="mu">${esc(r.type)} · from ${esc(r.node)} · ${r.bytes} bytes</div>`+(r.value!==undefined?`<pre>${esc(JSON.stringify(r.value,null,1))}</pre>`:'')+(r.jpeg?`<img src="data:image/jpeg;base64,${r.jpeg}">`:'')+(r.strings?`<details><summary class="mu">Text inside</summary><pre>${esc(r.strings.join('\n'))}</pre></details>`:'')+`<details><summary class="mu">Hex (first 96 bytes)</summary><pre>${r.hex}</pre></details>`}
let timer=null;
async function send(l,a){const s=+$('#spd').value;try{const r=await (await fetch('/api/drive',{method:'POST',body:JSON.stringify({ip:IP,topic:$('#dtopic').value,lin:l*s,ang:a*s*4,dur:0.4})})).json();
 $('#dstat').innerHTML=r.ok?(r.subscribers.length?'<span class="pill ok">sending</span> to '+esc(r.subscribers.join(', ')):'<span class="pill bad">no subscriber connected yet</span> - check PC firewall'):'<span class="pill bad">error</span> '+esc(r.error)}catch(e){}}
function stopNow(){clearInterval(timer);timer=null;fetch('/api/stop',{method:'POST',body:'{}'})}
document.querySelectorAll('.pad button[data-l]').forEach(b=>{const go=e=>{e.preventDefault();stopNow();const l=+b.dataset.l,a=+b.dataset.a;send(l,a);timer=setInterval(()=>send(l,a),200)};
 b.addEventListener('pointerdown',go);['pointerup','pointerleave','pointercancel'].forEach(ev=>b.addEventListener(ev,stopNow))});
document.addEventListener('visibilitychange',()=>{if(document.hidden)stopNow()});
if($('#ip').value)runCheck();
</script></body></html>"""

DEFAULT_IP = ""

if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Moorebot Scout local tester")
    ap.add_argument("--port", type=int, default=8000, help="web page port (default 8000)")
    ap.add_argument("--ip", default="", help="robot IP to prefill")
    a = ap.parse_args()
    DEFAULT_IP = a.ip
    PUB = TwistPublisher()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        me = s.getsockname()[0]
        s.close()
    except OSError:
        me = "127.0.0.1"
    print(f"Scout Tester running.\n  On this PC:     http://localhost:{a.port}\n"
          f"  On your phone:  http://{me}:{a.port}\n"
          "If Windows asks about the firewall, click Allow (private networks). Ctrl+C to quit.")
    ThreadingHTTPServer(("0.0.0.0", a.port), Web).serve_forever()
