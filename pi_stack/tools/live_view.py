#!/usr/bin/env python3
"""Live dashboard for the 7503 mission: field + robot + trail + camera.

Serves one page on http://<pi>:8095/ with
  /field.png   the map (live SLAM if it is publishing, else the saved field.pgm)
               with the four racks, the robot outline, its trail and the goal
  /cam.jpg     one frame from /camera/image_raw
  /state.json  machine readable snapshot (used by the page and by scripts)

Everything is read-only: this node publishes nothing but its own page.
"""
import argparse
import io
import json
import math
import os
import re
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
import csv
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from PIL import Image, ImageDraw, ImageFont
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

HERE = os.path.dirname(os.path.abspath(__file__))
DEF_MAP = os.path.join(HERE, '..', 'src', 'robot_navigation', 'maps')
ROBOT_HX, ROBOT_HY = 0.1144, 0.0945        # base_link half extents (CAR CAD)
RACK_HX, RACK_HY = 0.07, 0.175             # 140 x 350 mm cargo rack
CLEAR_WARN, CLEAR_BAD = 0.03, 0.01         # metres of chassis-to-rack clearance


def _rect_gap(x, y, yaw, cx, cy, ax, ay):
    """Signed clearance between the chassis rectangle and an axis aligned rack."""
    c, sn = math.cos(yaw), math.sin(yaw)
    A = [(x + dx * c - dy * sn, y + dx * sn + dy * c)
         for dx, dy in ((ROBOT_HX, ROBOT_HY), (ROBOT_HX, -ROBOT_HY),
                        (-ROBOT_HX, -ROBOT_HY), (-ROBOT_HX, ROBOT_HY))]
    B = [(cx + dx, cy + dy) for dx, dy in ((ax, ay), (ax, -ay), (-ax, -ay), (-ax, ay))]
    best = -1e9
    for poly in (A, B):
        for i in range(4):
            x1, y1 = poly[i]
            x2, y2 = poly[(i + 1) % 4]
            ex, ey = x2 - x1, y2 - y1
            n = math.hypot(ex, ey) or 1.0
            nx, ny = -ey / n, ex / n
            pa = [nx * px + ny * py for px, py in A]
            pb = [nx * px + ny * py for px, py in B]
            best = max(best, max(min(pb) - max(pa), min(pa) - max(pb)))
    return best
PREVIEW = 2.5                              # px per 0.01 m of extra margin


def _font(size):
    for name in ('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',
                 '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'):
        if os.path.exists(name):
            try:
                return ImageFont.truetype(name, size)
            except OSError:
                pass
    return ImageFont.load_default()


POSE_CSV = os.path.expanduser('~/dase7503/logs/pose.csv')


def log_pose(t, x, y, yaw):
    """Append one row per /odom message so the run can be plotted afterwards."""
    try:
        new = not os.path.exists(POSE_CSV)
        os.makedirs(os.path.dirname(POSE_CSV), exist_ok=True)
        with open(POSE_CSV, 'a', newline='') as fh:
            w = csv.writer(fh)
            if new:
                w.writerow(['t', 'x', 'y', 'yaw'])
            w.writerow(['%.3f' % t, '%.4f' % x, '%.4f' % y, '%.4f' % yaw])
    except Exception:
        pass


class Board:
    """Everything the page needs, guarded by one lock."""

    def __init__(self, map_dir, params_file):
        self.lock = threading.Lock()
        self.pose = None            # (x, y, yaw) in map
        self.pose_t = 0.0
        self.trail = []             # [(x, y)]
        self.scan = []              # [(x, y)] in map
        self.lift = '?'
        self.qr = ''
        self.goal = None
        self.state = ''
        self.log = []               # recent game_manager log lines
        self.grid = None            # (w, h, res, origin_x, origin_y, data)
        self.grid_t = 0.0
        self.base_img = None        # cached PGM
        self.cam_jpg = None
        self.cam_t = 0.0
        self.cmd = (0.0, 0.0, 0.0)
        self.cmd_t = 0.0
        self.odom_twist = (0.0, 0.0, 0.0)
        self.t0 = time.time()
        self.clear = {}          # letter -> clearance (m)
        self.min_gap = None      # worst clearance seen this session
        self.min_gap_at = None   # (letter, x, y, t)
        self._clear_t = 0.0
        self._clear_fh = None
        self.params = self._load_params(params_file)
        self.map_dir = map_dir

    # ---------------------------------------------------------------- params
    @staticmethod
    def _load_params(path):
        import yaml
        with open(path) as f:
            doc = yaml.safe_load(f) or {}
        if 'game_manager' in doc:
            doc = doc['game_manager'].get('ros__parameters', doc['game_manager'])
        return doc if isinstance(doc, dict) else {}

    @staticmethod
    def wheels(vx, vy, wz):
        """Mecanum inverse kinematics, same sum of half-base and half-track as the
        firmware ROBOT_APB = 0.1615 m, wheel radius 0.0324 m -> m/s per wheel."""
        apb = 0.1615
        return (vx - vy - wz * apb, vx + vy + wz * apb,
                vx + vy - wz * apb, vx - vy + wz * apb)

    def update_clearance(self, x, y, yaw):
        """Chassis-to-rack clearance, 10 Hz, independent of who asks for a picture."""
        now = time.time()
        if now - self._clear_t < 0.10:
            return
        self._clear_t = now
        gaps, worst = {}, (9.9, '')
        for letter, rx, ry in self.racks():
            if math.hypot(x - rx, y - ry) < 0.32:
                continue                         # docking into this rack: overlap is intended
            g = _rect_gap(x, y, yaw, rx, ry, RACK_HX, RACK_HY)
            gaps[letter] = g
            if g < worst[0]:
                worst = (g, letter)
        with self.lock:
            self.clear = gaps
            if self.min_gap is None or worst[0] < self.min_gap:
                self.min_gap = worst[0]
                self.min_gap_at = (worst[1], x, y, now - self.t0)
        try:
            if self._clear_fh is None:
                path = os.path.join(os.path.expanduser('~'), 'dase7503', 'logs', 'clearance.csv')
                os.makedirs(os.path.dirname(path), exist_ok=True)
                self._clear_fh = open(path, 'w', newline='')
                self._clear_fh.write('t,x,y,yaw,min_gap,nearest,'
                                     + ','.join('gap_' + k for k in 'ABCD') + '\n')
            self._clear_fh.write('%.3f,%.4f,%.4f,%.3f,%.4f,%s,%s\n' % (
                now - self.t0, x, y, yaw, worst[0], worst[1] or '-',
                ','.join('%.4f' % gaps.get(k, float('nan')) for k in 'ABCD')))
            self._clear_fh.flush()
        except OSError:
            pass

    def racks(self):
        out = []
        cx = self.params.get('rack_cx') or {}
        cy = self.params.get('rack_cy') or {}
        for letter in ('A', 'B', 'C', 'D'):
            x = self.params.get(f'rack_{letter.lower()}_cx', cx.get(letter))
            y = self.params.get(f'rack_{letter.lower()}_cy', cy.get(letter))
            if x is None or y is None:
                continue
            out.append((letter, float(x), float(y)))
        return out

    def slots(self):
        out = []
        for p in (self.params.get('destination_points') or []):
            if isinstance(p, (list, tuple)) and len(p) >= 2:
                out.append((float(p[0]), float(p[1])))
            elif isinstance(p, dict) and 'x' in p:
                out.append((float(p['x']), float(p['y'])))
        return out

    # ---------------------------------------------------------------- render
    def _map_image(self):
        """Saved field.pgm as a picture, with its 0.05 m grid geometry."""
        pgm = os.path.join(self.map_dir, 'field.pgm')
        yml = os.path.join(self.map_dir, 'field.yaml')
        if not os.path.exists(pgm):
            return None, (0.05, 0.0, 0.0, 0, 0)
        img = Image.open(pgm).convert('L')
        res, ox, oy = 0.05, -0.35, -0.35
        if os.path.exists(yml):
            with open(yml) as f:
                for line in f:
                    if line.startswith('resolution:'):
                        res = float(line.split(':')[1])
                    elif line.startswith('origin:'):
                        nums = re.findall(r'-?\d+\.?\d*', line)
                        if len(nums) >= 2:
                            ox, oy = float(nums[0]), float(nums[1])
        return img, (res, ox, oy, img.width, img.height)

    def render(self):
        with self.lock:
            grid = self.grid
            pose = self.pose
            trail = list(self.trail)
            scan = list(self.scan)
            goal = self.goal
            lift = self.lift
            state = self.state
            log = list(self.log)[-9:]
            qr = self.qr
            cam_age = time.time() - self.cam_t
        if grid is not None:
            w, h, res, ox, oy, data = grid
            img = Image.new('L', (w, h), 127)
            px = img.load()
            for j in range(h):
                row = (h - 1 - j) * w
                for i in range(w):
                    v = data[row + i]
                    if v < 0:
                        px[i, j] = 127
                    else:
                        px[i, j] = max(0, 254 - int(v * 254 / 100))
            img = img.transpose(Image.FLIP_TOP_BOTTOM)
        else:
            img, (res, ox, oy, w, h) = self._map_image()
            if img is None:
                img = Image.new('L', (760, 560), 127)
                res, ox, oy, w, h = 0.05, -0.35, -0.35, 760, 560
        scale = max(2, int(round(780.0 / max(1, w))))   # aim for ~780 px wide
        img = img.convert('RGB').resize((w * scale, h * scale), Image.NEAREST)
        d = ImageDraw.Draw(img, 'RGBA')

        def to_px(x, y):
            return ((x - ox) / res * scale, (h - (y - oy) / res) * scale)

        gaps = dict(self.clear)
        # racks and slots are drawn from the parameter file so they never lie
        for letter, x, y in self.racks():
            cx, cy = to_px(x, y)
            hx, hy = 0.07 / res * scale, 0.175 / res * scale
            tight = math.hypot((pose[0] if pose else 9) - x, (pose[1] if pose else 9) - y) > 0.32 \
                and gaps.get(letter, 9.9) < CLEAR_WARN
            d.rectangle([cx - hx, cy - hy, cx + hx, cy + hy],
                        fill=(255, 90, 60, 90) if gaps.get(letter, 9.9) < CLEAR_BAD
                        else (255, 196, 60, 60) if not tight else (255, 120, 60, 90),
                        outline=(210, 40, 40, 255) if tight else (196, 130, 0, 230),
                        width=3 if tight else 2)
            d.text((cx - 4, cy - 8), letter, font=_font(18), fill=(90, 60, 0, 255))
        for (x, y) in self.slots():
            cx, cy = to_px(x, y)
            hx, hy = 0.07 / res * scale, 0.175 / res * scale
            d.rectangle([cx - hx, cy - hy, cx + hx, cy + hy], outline=(40, 120, 40, 200), width=2)
        if goal:
            gx, gy = to_px(goal[0], goal[1])
            d.line([gx - 7, gy - 7, gx + 7, gy + 7], fill=(220, 30, 30, 235), width=3)
            d.line([gx - 7, gy + 7, gx + 7, gy - 7], fill=(220, 30, 30, 235), width=3)
        if len(trail) > 1:
            d.line([to_px(x, y) for x, y in trail], fill=(30, 90, 220, 200), width=2)
        for (x, y) in scan[::3]:
            p = to_px(x, y)
            d.ellipse([p[0] - 1, p[1] - 1, p[0] + 1, p[1] + 1], fill=(0, 170, 170, 170))
        if pose:
            x, y, yaw = pose
            c, s = math.cos(yaw), math.sin(yaw)
            pts = []
            for dx, dy in ((ROBOT_HX, ROBOT_HY), (ROBOT_HX, -ROBOT_HY),
                           (-ROBOT_HX, -ROBOT_HY), (-ROBOT_HX, ROBOT_HY)):
                pts.append(to_px(x + dx * c - dy * s, y + dx * s + dy * c))
            d.polygon(pts, fill=(30, 30, 30, 225), outline=(255, 255, 255, 255))
            nose = to_px(x + 0.16 * c, y + 0.16 * s)
            front = to_px(x, y)
            d.line([front, nose], fill=(255, 60, 60, 255), width=3)

        head = f'{state}   lift={lift}   t={time.time() - self.t0:6.1f} s'
        d.rectangle([0, 0, img.width, 52], fill=(255, 255, 255, 225))
        d.text((8, 4), head, font=_font(18), fill=(20, 20, 20, 255))
        if self.min_gap is not None:
            now_gap = min(gaps.values()) if gaps else float('nan')
            now_l = min(gaps, key=gaps.get) if gaps else '-'
            col = (200, 20, 20, 255) if now_gap < CLEAR_BAD else \
                  (200, 100, 0, 255) if now_gap < CLEAR_WARN else (20, 110, 20, 255)
            worst_txt = '   worst %+.3f m (%s @ %.1f s)' % (self.min_gap,
                                                            self.min_gap_at[0],
                                                            self.min_gap_at[3])
            d.text((8, 28), 'clearance now %+.3f m (%s)%s' % (now_gap, now_l, worst_txt),
                   font=_font(16), fill=col)
        for i, line in enumerate(log):
            d.text((8, 34 + i * 17), line[:78], font=_font(13), fill=(40, 40, 40, 230))
        if qr:
            d.text((8, img.height - 22), f'QR: {qr}'[:80], font=_font(14), fill=(0, 90, 0, 255))
        if 0 <= cam_age < 3:
            pass
        buf = io.BytesIO()
        img.save(buf, 'PNG', compress_level=1)
        return buf.getvalue()


class Http(BaseHTTPRequestHandler):
    board = None

    def log_message(self, *a):
        pass

    def _send(self, body, ctype):
        self.send_response(200)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        b = self.board
        if self.path.startswith('/field.png'):
            self._send(b.render(), 'image/png')
        elif self.path.startswith('/cam.jpg'):
            with b.lock:
                jpg = b.cam_jpg
            self._send(jpg or b'\x00', 'image/jpeg')
        elif self.path.startswith('/reset'):
            with b.lock:
                b.trail.clear()
                b.log.clear()
                b.scan.clear()
            self._send(b'{"ok":true}', 'application/json')
        elif self.path.startswith('/hw.json'):
            with b.lock:
                vx, vy, wz = b.cmd
                cmd_age = time.time() - b.cmd_t
                lift = b.lift
            wheels = b.wheels(vx, vy, wz) if cmd_age < 0.6 else (0.0, 0.0, 0.0, 0.0)
            doc = dict(vx=vx, vy=vy, wz=wz, wheels=wheels,
                       lift=lift, angle=(90 if lift == 'up' else 50 if lift == 'down' else None),
                       cmd_age=round(cmd_age, 2))
            self._send(json.dumps(doc).encode(), 'application/json')
        elif self.path.startswith('/hw'):
            self._send(PAGE_HW.encode(), 'text/html; charset=utf-8')
        elif self.path.startswith('/state.json'):
            with b.lock:
                doc = dict(pose=b.pose, state=b.state, lift=b.lift, trail=len(b.trail),
                           min_gap=b.min_gap, clear=b.clear,
                           racks=[(a, round(x, 3), round(y, 3)) for a, x, y in b.racks()])
            self._send(json.dumps(doc, default=str).encode(), 'application/json')
        else:
            self._send(PAGE.encode(), 'text/html; charset=utf-8')


PAGE_HW = """<!doctype html><html><head><meta charset="utf-8">
<title>wheels + servo</title><style>
body{margin:0;background:#0f1216;color:#e6e6e6;font:14px/1.5 system-ui,sans-serif}
h1{font-size:16px;margin:14px 0 4px 18px;color:#8fd}
.row{display:flex;gap:28px;align-items:center;padding:0 18px}
.box{background:#161b22;border:1px solid #263041;border-radius:10px;padding:14px 18px}
.w{position:relative;width:96px;height:96px}
.w .rim{position:absolute;inset:0;border-radius:50%;border:6px solid #2c3a4f;
        background:radial-gradient(circle at 40% 35%,#3b4b63,#161c26)}
.w .sp{position:absolute;left:50%;top:50%;width:8px;height:70px;margin:-35px 0 0 -4px;
       background:linear-gradient(#7de2d1,#2aa198);border-radius:4px;transform-origin:50% 50%}
.w .sp.b{transform:rotate(60deg)}.w .sp.c{transform:rotate(120deg)}
.lbl{text-align:center;font-size:12px;color:#8aa;margin-top:6px}
.servo{position:relative;width:120px;height:120px}
.servo .hub{position:absolute;left:44px;top:44px;width:32px;height:32px;border-radius:50%;
            background:#3b4b63;border:3px solid #2c3a4f}
.servo .arm{position:absolute;left:58px;top:60px;width:78px;height:8px;margin-top:-4px;
            background:linear-gradient(90deg,#ffb347,#ff7b00);border-radius:4px;
            transform-origin:0 50%}
.big{font-size:26px;font-weight:600}
code{color:#9ecbff}
</style></head><body>
<h1>wheels + servo — live from /cmd_vel and /lift_state</h1>
<div class="row" style="margin-top:8px">
  <div class="box">
    <div style="display:flex;gap:26px">
      <div><div class="w"><div class="rim"></div><div class="sp" id="s0"></div><div class="sp b" id="s1"></div><div class="sp c" id="s2"></div></div><div class="lbl">front-left</div></div>
      <div><div class="w"><div class="rim"></div><div class="sp" id="s3"></div><div class="sp b" id="s4"></div><div class="sp c" id="s5"></div></div><div class="lbl">front-right</div></div>
    </div>
    <div style="display:flex;gap:26px;margin-top:12px">
      <div><div class="w"><div class="rim"></div><div class="sp" id="s6"></div><div class="sp b" id="s7"></div><div class="sp c" id="s8"></div></div><div class="lbl">rear-left</div></div>
      <div><div class="w"><div class="rim"></div><div class="sp" id="s9"></div><div class="sp b" id="s10"></div><div class="sp c" id="s11"></div></div><div class="lbl">rear-right</div></div>
    </div>
  </div>
  <div class="box" style="text-align:center">
    <div class="servo"><div class="hub"></div><div class="arm" id="arm"></div></div>
    <div class="lbl">lift servo S1</div><div class="big" id="ang">—</div>
  </div>
  <div class="box" style="min-width:230px">
    <div class="big" id="vec">v 0.000 / 0.000 · w 0.000</div>
    <div style="margin-top:10px;color:#8aa">wheel speeds (m/s)</div>
    <div id="ws" style="font-family:ui-monospace,monospace;font-size:13px"></div>
  </div>
</div>
<script>
const ang=[0,0,0,0], sp=[0,0,0,0];
let target=[0,0,0,0], servo=null;
async function poll(){
  try{
    const j = await (await fetch('/hw.json?'+Date.now())).json();
    target = j.wheels.map(v=>v/0.0324);      // rad/s
    servo = j.angle;
    document.getElementById('vec').textContent =
      `v ${j.vx.toFixed(3)} / ${j.vy.toFixed(3)} · w ${j.wz.toFixed(3)}`;
    document.getElementById('ang').textContent = servo===null? '—' : servo+'°';
    document.getElementById('arm').style.transform = `rotate(${servo===null?0:servo}deg)`;
    document.getElementById('ws').innerHTML = j.wheels.map((v,i)=>
      `w${i+1}  ${v>=0?'+':''}${v.toFixed(3)}`).join('<br>');
  }catch(e){}
}
function spin(){
  for(let w=0; w<4; w++){
    sp[w] += target[w]*0.016;                 // integrate ~60 fps
    for(let k=0;k<3;k++){
      const el=document.getElementById('s'+(w*3+k));
      el.style.transform = `rotate(${(sp[w]*57.2958 + k*60).toFixed(1)}deg)`;
    }
  }
  requestAnimationFrame(spin);
}
poll(); setInterval(poll, 300); requestAnimationFrame(spin);
</script></body></html>"""

PAGE = """<!doctype html><html><head><meta charset="utf-8">
<title>DASE7503 live</title><style>
body{margin:0;background:#111;color:#ddd;font:14px/1.4 system-ui,sans-serif}
.wrap{display:flex;gap:8px;padding:8px}
.map{flex:1 1 auto}.cam{flex:0 0 34%}
img{width:100%;height:auto;display:block;border-radius:6px;background:#222}
h1{font-size:15px;margin:0 0 6px 2px;color:#9cf}#t{color:#888;font-size:12px}
</style></head><body><div class="wrap">
<div class="map"><h1>field · robot · trail</h1><img id="m"><div id="t"></div></div>
<div class="cam"><h1>camera</h1><img id="c"></div>
</div><script>
const m=document.getElementById('m'),c=document.getElementById('c'),t=document.getElementById('t');
function tick(){m.src='/field.png?'+Date.now();c.src='/cam.jpg?'+Date.now();}
tick();setInterval(tick,700);
</script></body></html>"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=8095)
    ap.add_argument('--map-dir', default=DEF_MAP)
    ap.add_argument('--params-file', default=os.path.join(
        HERE, '..', 'src', 'game_manager', 'config', 'game_params.yaml'))
    ap.add_argument('--log', default=os.path.expanduser('~/dase7503/logs/game_manager.log'))
    ap.add_argument('--no-camera', action='store_true')
    args = ap.parse_args()

    rclpy.init()
    board = Board(os.path.abspath(args.map_dir), os.path.abspath(args.params_file))
    node = rclpy.create_node('live_view')

    best_effort = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT,
                             history=QoSHistoryPolicy.KEEP_LAST, durability=QoSDurabilityPolicy.VOLATILE)
    latched = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.RELIABLE,
                         history=QoSHistoryPolicy.KEEP_LAST, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)

    def on_odom(msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.z * q.z + q.y * q.y))
        p = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)
        with board.lock:
            if not board.trail or math.hypot(p[0] - board.trail[-1][0], p[1] - board.trail[-1][1]) > 0.02:
                board.trail.append((p[0], p[1]))
                board.trail = board.trail[-4000:]
            board.pose = p
            board.pose_t = time.time()
        log_pose(time.time(), p[0], p[1], p[2])
        board.update_clearance(p[0], p[1], p[2])

    def on_amcl(msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.z * q.z + q.y * q.y))
        with board.lock:
            board.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def on_map(msg):
        with board.lock:
            board.grid = (msg.info.width, msg.info.height, msg.info.resolution,
                          msg.info.origin.position.x, msg.info.origin.position.y,
                          list(msg.data))
            board.grid_t = time.time()

    def on_scan(msg):
        with board.lock:
            pose = board.pose
        if pose is None:
            return
        pts = []
        a = msg.angle_min
        for r in msg.ranges:
            if msg.range_min < r < 20.0:
                pts.append((pose[0] + r * math.cos(pose[2] + a),
                            pose[1] + r * math.sin(pose[2] + a)))
            a += msg.angle_increment
        with board.lock:
            board.scan = pts

    def on_cmd(msg):
        with board.lock:
            board.cmd = (msg.linear.x, msg.linear.y, msg.angular.z)
            board.cmd_t = time.time()

    def on_lift(msg):
        with board.lock:
            board.lift = msg.data

    def on_qr(msg):
        with board.lock:
            board.qr = msg.data[:90]
            if 'RACK' in msg.data or 'START' in msg.data or 'END' in msg.data:
                pass

    node.create_subscription(Odometry, '/odom', on_odom, 10)
    from geometry_msgs.msg import Twist
    node.create_subscription(Twist, '/cmd_vel', on_cmd, 10)
    node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', on_amcl, 10)
    node.create_subscription(OccupancyGrid, '/map', on_map, latched)
    node.create_subscription(LaserScan, '/scan', on_scan, best_effort)
    node.create_subscription(String, '/lift_state', on_lift, 10)
    node.create_subscription(String, '/qr_detected', on_qr, 10)
    if not args.no_camera:
        try:
            from cv_bridge import CvBridge
            from sensor_msgs.msg import Image
            import cv2
            bridge = CvBridge()

            def on_img(msg):
                try:
                    frame = bridge.imgmsg_to_cv2(msg, 'bgr8')
                except Exception:
                    return
                ok, buf = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), 55])
                if ok:
                    with board.lock:
                        board.cam_jpg = buf.tobytes()
                        board.cam_t = time.time()

            node.create_subscription(Image, '/camera/image_raw', on_img, best_effort)
        except Exception as exc:                      # pragma: no cover
            node.get_logger().warn(f'camera view off: {exc}')

    # game_manager writes its state lines into a log file; mirror the tail
    def follow_log():
        path = os.path.expanduser(args.log)
        pos, carry = 0, ''
        while True:
            try:
                if os.path.exists(path):
                    with open(path, 'r', errors='replace') as f:
                        f.seek(pos)
                        chunk = f.read()
                        pos = f.tell()
                    for line in (carry + chunk).splitlines():
                        if not line.endswith('\n'):
                            carry = line
                            continue
                        txt = line.strip()
                        m = re.search(r'\]\s+([A-Z_]+):?\s*(.*)$', txt)
                        body = m.group(0)[2:] if m else txt
                        if 'state ->' in body or 'scanned' in body or 'delivered' in body \
                                or 'failed' in body or 'finished' in body:
                            with board.lock:
                                board.log.append(body[:110])
                                board.log = board.log[-40:]
                            if 'state ->' in body:
                                with board.lock:
                                    board.state = body.split('state ->')[-1].strip()
                            for pat in (r'driving to \(([-\d.]+), ([-\d.]+)',
                                        r'goal \(([-\d.]+), ([-\d.]+)'):
                                g = re.search(pat, body)
                                if g:
                                    with board.lock:
                                        board.goal = (float(g.group(1)), float(g.group(2)))
            except Exception:
                pass
            time.sleep(0.5)

    threading.Thread(target=follow_log, daemon=True).start()
    Http.board = board
    srv = ThreadingHTTPServer(('0.0.0.0', args.port), Http)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    node.get_logger().info(f'live view on http://0.0.0.0:{args.port}/ '
                           f'(map dir {args.map_dir}, {len(board.racks())} racks)')
    try:
        rclpy.spin(node)
    finally:
        srv.shutdown()


if __name__ == '__main__':
    main()
