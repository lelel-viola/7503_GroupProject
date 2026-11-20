#!/usr/bin/env python3
"""Keyboard teleop from any browser on the same network.

Why this exists
---------------
You want to drive the robot with the laptop keyboard.  The laptop has no ROS 2
installed, and installing RCL on Windows just to press arrow keys is silly.
So this script runs on the Pi, serves one HTML page, and turns key presses into
`geometry_msgs/Twist` on `/cmd_vel`.

    # on the Pi
    python3 pi_stack/tools/web_teleop.py                 # http://<pi-ip>:8080
    python3 pi_stack/tools/web_teleop.py --vmax 0.10     # slower
    python3 pi_stack/tools/web_teleop.py --dry-run       # no ROS, just print

Keys
----
    w / ↑      forward          s / ↓      backward
    a / ←      strafe left      d / →      strafe right
    q          rotate left      e          rotate right
    space      stop             shift      half speed

Safety
------
* **Deadman switch**: if the page stops sending (tab closed, WiFi gone, laptop
  sleeps) the publisher drops to zero within `--deadman` seconds.
* **Hard cap**: `--vmax` / `--wmax` clamp whatever the page sends, so a stuck
  slider cannot command 1 m/s into a 3 m field.
* The page shows the command that is actually being published, not the one you
  asked for.

Do not run this at the same time as a mission: `game_manager` and this script
both publish `/cmd_vel`, and they will fight.
"""

import argparse
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>7503 teleop</title>
<style>
 :root { color-scheme: dark; }
 body { margin:0; font:16px/1.5 system-ui,sans-serif; background:#14161a; color:#e8e8ea;
        display:flex; flex-direction:column; align-items:center; justify-content:center;
        min-height:100vh; gap:18px; }
 h1 { font-size:18px; font-weight:600; margin:0; color:#9aa0a6; letter-spacing:.08em; }
 #pad { display:grid; grid-template-columns:repeat(3,74px); grid-template-rows:repeat(3,74px);
        gap:8px; }
 .k { display:flex; align-items:center; justify-content:center; border-radius:12px;
      background:#23262d; border:1px solid #333842; font-size:20px; font-weight:600;
      user-select:none; transition:background .06s; }
 .k.on { background:#2f6fed; border-color:#2f6fed; color:#fff; }
 .k.blank { background:transparent; border:none; }
 #row { display:flex; gap:10px; align-items:center; }
 #row label { font-size:13px; color:#9aa0a6; }
 #stop { padding:12px 26px; border-radius:12px; background:#b3261e; border:1px solid #d93025;
         color:#fff; font-size:16px; font-weight:600; cursor:pointer; }
 #cmd { font-family:ui-monospace,monospace; font-size:14px; color:#9aa0a6; min-height:1.4em; }
 #warn { font-size:13px; color:#e8a33d; min-height:1.2em; }
 input[type=range] { width:150px; }
</style></head>
<body>
<h1>DASE7503 &middot; KEYBOARD TELEOP</h1>
<div id="pad">
  <div class="k blank"></div><div class="k" data-k="fwd">&#9650;</div><div class="k blank"></div>
  <div class="k" data-k="left">&#9668;</div><div class="k" data-k="stop">&#9632;</div><div class="k" data-k="right">&#9658;</div>
  <div class="k" data-k="rotl">&#8630;</div><div class="k" data-k="back">&#9660;</div><div class="k" data-k="rotr">&#8631;</div>
</div>
<div id="row">
  <label>speed <input id="sp" type="range" min="0.2" max="1" step="0.05" value="1"></label>
  <span id="spv">100%</span>
</div>
<button id="stop">STOP</button>
<div id="cmd">waiting for keys…</div>
<div id="warn"></div>
<script>
const keys = {fwd:0,back:0,left:0,right:0,rotl:0,rotr:0};
const els = {};
document.querySelectorAll('.k[data-k]').forEach(e => {
  const k = e.dataset.k; els[k] = e;
  const on = ev => { ev.preventDefault(); if (k === 'stop') return send(true); keys[k] = 1; paint(); pump(); };
  const off = ev => { ev.preventDefault(); if (k === 'stop') return; keys[k] = 0; paint(); pump(); };
  e.addEventListener('mousedown', on); e.addEventListener('touchstart', on, {passive:false});
  e.addEventListener('mouseup', off); e.addEventListener('touchend', off);
  e.addEventListener('mouseleave', off);
});
function paint(){ for (const k in els) if (k !== 'stop') els[k].classList.toggle('on', !!keys[k]); }
const map = {ArrowUp:'fwd', ArrowDown:'back', ArrowLeft:'left', ArrowRight:'right',
             w:'fwd', s:'back', a:'left', d:'right', q:'rotl', e:'rotr'};
addEventListener('keydown', ev => {
  if (ev.code === 'Space') { ev.preventDefault(); return send(true); }
  const k = map[ev.key.length === 1 ? ev.key.toLowerCase() : ev.key];
  if (!k) return; ev.preventDefault(); keys[k] = 1; paint(); pump();
});
addEventListener('keyup', ev => {
  const k = map[ev.key.length === 1 ? ev.key.toLowerCase() : ev.key];
  if (!k) return; ev.preventDefault(); keys[k] = 0; paint(); pump();
});
addEventListener('blur', () => { for (const k in keys) keys[k] = 0; paint(); pump(); });
const sp = document.getElementById('sp'), spv = document.getElementById('spv');
sp.oninput = () => { spv.textContent = Math.round(sp.value*100) + '%'; pump(); };
document.getElementById('stop').onclick = () => send(true);
let last = 0;
async function post(path, body){
  try {
    const r = await fetch(path, {method:'POST', body: JSON.stringify(body)});
    if (!r.ok) throw 0;
    const j = await r.json();
    document.getElementById('cmd').textContent = j.cmd;
    document.getElementById('warn').textContent = j.warn || '';
  } catch { document.getElementById('warn').textContent = 'link lost — motors should be stopped'; }
}
function pump(){ post('/keys', {...keys, scale: parseFloat(sp.value)}); }
function send(stop){ if (stop) { for (const k in keys) keys[k] = 0; paint(); post('/stop', {}); } }
setInterval(pump, 100);   // heartbeat: keeps the deadman alive while a key is held
</script></body></html>
"""


class State:
    def __init__(self, vmax: float, wmax: float, deadman: float, strafe_scale: float):
        self.lock = threading.Lock()
        self.keys = dict.fromkeys(("fwd", "back", "left", "right", "rotl", "rotr"), 0)
        self.scale = 1.0
        self.last_rx = 0.0
        self.vmax = vmax
        self.wmax = wmax
        self.deadman = deadman
        self.strafe_scale = strafe_scale
        self.cmd = (0.0, 0.0, 0.0)
        self.note = ""

    def update(self, payload: dict):
        with self.lock:
            for k in self.keys:
                self.keys[k] = 1 if payload.get(k) else 0
            try:
                self.scale = min(1.0, max(0.05, float(payload.get("scale", self.scale))))
            except (TypeError, ValueError):
                pass
            self.last_rx = time.monotonic()

    def stop(self):
        with self.lock:
            for k in self.keys:
                self.keys[k] = 0
            self.last_rx = time.monotonic()

    def twist(self):
        with self.lock:
            fresh = (time.monotonic() - self.last_rx) < self.deadman
            k = self.keys if fresh else dict.fromkeys(self.keys, 0)
            s = self.scale
            vx = (k["fwd"] - k["back"]) * self.vmax * s
            vy = (k["left"] - k["right"]) * self.vmax * s * self.strafe_scale
            wz = (k["rotl"] - k["rotr"]) * self.wmax * s
            self.cmd = (vx, vy, wz)
            self.note = "" if fresh else ("deadman: no keys for %.1f s" % self.deadman)
            return self.cmd, self.note


def make_handler(state: State, topic: str):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *_args):
            pass  # the Pi console is noisy enough

        def _send(self, code, body, ctype="application/json"):
            data = body.encode() if isinstance(body, str) else body
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self._send(200, PAGE, "text/html; charset=utf-8")
            elif self.path == "/state":
                cmd, note = state.twist()
                self._send(200, json.dumps({
                    "cmd": "%s vx=%+.2f vy=%+.2f wz=%+.2f" % (topic, *cmd),
                    "warn": note,
                }))
            else:
                self._send(404, json.dumps({"error": "not found"}))

        def do_POST(self):
            length = int(self.headers.get("Content-Length") or 0)
            raw = self.rfile.read(length) if length else b"{}"
            try:
                payload = json.loads(raw or b"{}")
            except json.JSONDecodeError:
                payload = {}
            if self.path == "/keys":
                state.update(payload)
            elif self.path == "/stop":
                state.stop()
            else:
                return self._send(404, json.dumps({"error": "not found"}))
            cmd, note = state.twist()
            self._send(200, json.dumps({
                "cmd": "%s vx=%+.2f vy=%+.2f wz=%+.2f" % (topic, *cmd),
                "warn": note,
            }))

    return Handler


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--topic", default="/cmd_vel")
    ap.add_argument("--vmax", type=float, default=0.20, help="m/s cap (DWB max_vel_x is 0.25)")
    ap.add_argument("--wmax", type=float, default=1.0, help="rad/s cap")
    ap.add_argument("--strafe", type=float, default=0.7,
                    help="lateral speed as a fraction of vmax; mecanum wheels slip sideways")
    ap.add_argument("--deadman", type=float, default=0.5, help="seconds without keys before stop")
    ap.add_argument("--rate", type=float, default=20.0, help="publish rate in Hz")
    ap.add_argument("--dry-run", action="store_true", help="serve the page but do not publish")
    args = ap.parse_args()

    state = State(args.vmax, args.wmax, args.deadman, args.strafe)
    server = ThreadingHTTPServer((args.host, args.port), make_handler(state, args.topic))
    threading.Thread(target=server.serve_forever, daemon=True).start()

    local = "127.0.0.1"
    try:
        import socket
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("192.168.43.1", 80))   # no packets, just picks the route
        local = s.getsockname()[0]
        s.close()
    except OSError:
        pass
    print("web teleop on  http://%s:%d/   (keys: wasd / arrows / q e / space)"
          % (local, args.port), flush=True)
    print("publishing %s at %.0f Hz, caps v=%.2f m/s w=%.2f rad/s, deadman %.1f s"
          % (args.topic, args.rate, args.vmax, args.wmax, args.deadman), flush=True)

    if args.dry_run:
        while True:
            cmd, note = state.twist()
            print("dry-run vx=%+.2f vy=%+.2f wz=%+.2f %s" % (*cmd, note), flush=True)
            time.sleep(1.0)

    import rclpy
    from geometry_msgs.msg import Twist

    rclpy.init()
    node = rclpy.create_node("web_teleop")
    pub = node.create_publisher(Twist, args.topic, 10)
    msg = Twist()

    def tick():
        (vx, vy, wz), _ = state.twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = float(wz)
        pub.publish(msg)

    node.create_timer(1.0 / args.rate, tick)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        msg.linear.x = msg.linear.y = msg.angular.z = 0.0
        pub.publish(msg)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
