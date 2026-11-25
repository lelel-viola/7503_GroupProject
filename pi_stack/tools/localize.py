#!/usr/bin/env python3
"""Spin one full turn, scan with the lidar, and work out where we are on the field.

No prior map, no trust in the odometry beyond the yaw turned during the spin:
the merged 360 degree cloud is fitted against the field rectangle
(walls at x=0, x=W, y=0, y=H; default 3.02 x 2.00 m).

Prints, in order:
  1. spin progress and how many scans were merged
  2. the long straight segments that survived the line test
  3. the best rectangle fit: (x, y, yaw) in field coordinates plus the fit error
  4. optionally keeps broadcasting map -> odom so the task stack can use it

  python3 tools/localize.py              # measure and print only
  python3 tools/localize.py --publish    # keep map->odom pinned to the result
"""
import argparse
import io
import json
import math
import urllib.request

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster

FEED = 'http://127.0.0.1:8097'
MIN_R, MAX_R = 0.40, 4.00
SEG_DEG, SEG_JUMP, SEG_MAX, SEG_MIN = 3.0, 0.22, 400, 12
LINE_RMS, KEEP = 0.025, 30
W, H = 3.02, 2.00


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def telemetry():
    with urllib.request.urlopen(FEED + '/telemetry.json', timeout=4.0) as fh:
        return json.load(fh)


def drive(vx, vy, wz):
    body = json.dumps({'vx': vx, 'vy': vy, 'wz': wz}).encode()
    req = urllib.request.Request(FEED + '/drive', data=body,
                                 headers={'Content-Type': 'application/json'})
    try:
        urllib.request.urlopen(req, timeout=1.5).read()
    except Exception:
        pass


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Localizer(Node):
    def __init__(self):
        super().__init__('localizer')
        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        self.yaw = None
        self.frames = []
        self.create_subscription(Odometry, '/odom_raw', self.on_odom, qos)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos)

    def on_odom(self, msg):
        self.yaw = quat_to_yaw(msg.pose.pose.orientation)

    def on_scan(self, msg):
        if self.yaw is None:
            return
        r = np.asarray(msg.ranges, dtype=float)
        inc = float(msg.angle_increment)
        a = float(msg.angle_min) + inc * np.arange(len(r), dtype=float)
        ok = np.isfinite(r) & (r > MIN_R) & (r < MAX_R)
        if ok.sum() < 20:
            return
        self.frames.append({'yaw': self.yaw, 'a': a[ok], 'r': r[ok]})


def _fit(xs, ys):
    mx, my = xs.mean(), ys.mean()
    _, _, vt = np.linalg.svd(np.stack([xs - mx, ys - my], axis=1), full_matrices=False)
    n = vt[1] / np.linalg.norm(vt[1])
    res = n[0] * (xs - mx) + n[1] * (ys - my)
    rms = float(np.sqrt((res ** 2).mean()))
    return n, float(n[0] * mx + n[1] * my), rms, res


def _best_split(xs, ys):
    """Where to cut a piece so both halves are as straight as possible."""
    n = len(xs)
    best = None
    for k in range(SEG_MIN, n - SEG_MIN + 1, 2):
        _, _, r1, _ = _fit(xs[:k], ys[:k])
        _, _, r2, _ = _fit(xs[k:], ys[k:])
        cost = r1 * k + r2 * (n - k)
        if best is None or cost < best[0]:
            best = (cost, k)
    return None if best is None else best[1]


def _cut(xs, ys, depth, out):
    """Keep the straight pieces, halve the ones that are not straight."""
    if len(xs) < SEG_MIN:
        return
    n, d, rms, res = _fit(xs, ys)
    if rms <= LINE_RMS:
        if len(xs) <= SEG_MAX:
            out.append((xs, ys, n, d, rms))
        return
    if depth >= 8 or len(xs) < 2 * SEG_MIN:
        return
    k = _best_split(xs, ys)
    if k is None:
        return
    _cut(xs[:k], ys[:k], depth + 1, out)
    _cut(xs[k:], ys[k:], depth + 1, out)


def segments(px, py):
    """Split the point ring into straight pieces and keep the good line fits."""
    ang = np.arctan2(py, px)
    order = np.argsort(ang)
    px, py, ang = px[order], py[order], ang[order]
    gap = np.abs(np.diff(np.append(ang, ang[0] + 2.0 * math.pi)))
    step = np.hypot(np.diff(np.append(px, px[0])), np.diff(np.append(py, py[0])))
    brk = (gap > math.radians(SEG_DEG)) | (step > SEG_JUMP)
    ids = np.cumsum(brk)
    raw = []
    for k in np.unique(ids):
        m = ids == k
        if m.sum() >= SEG_MIN:
            _cut(px[m], py[m], 0, raw)
    out = []
    for xs, ys, n, d, rms in raw:
        if d < 0.0:
            n, d = -n, -d
        out.append({'n': n, 'd': d, 'ang': math.degrees(math.atan2(n[1], n[0])),
                    'beams': int(len(xs)), 'rms': rms})
    out = [s for s in out if s['beams'] >= KEEP]
    out.sort(key=lambda s: -s['beams'])
    keep = []
    for s in out:
        dup = False
        for k in keep:
            da = abs(wrap(math.radians(s['ang'] - k['ang'])))
            if (da < math.radians(8.0) or abs(da - math.pi) < math.radians(8.0)) \
                    and abs(s['d'] - k['d']) < 0.05:
                dup = True
                break
        if not dup:
            keep.append(s)
    return keep


def _cluster_1d(vals, tol=0.06):
    """Tightest group of candidate translations, and how wide it is."""
    vals = sorted(vals)
    best = None
    for v in vals:
        grp = [x for x in vals if abs(x - v) <= tol]
        spread = max(grp) - min(grp)
        if best is None or (len(grp), -spread) > (len(best[0]), -best[1]):
            best = (grp, spread)
    return best


def _best_translation(items, size):
    """Best offset along one axis, given (offset, normal component) per line.

    The robot has to sit inside the field, so only t in [0, size] is tried; each
    line is allowed to be either of the two walls on that axis.
    """
    ts = np.arange(0.0, size + 1e-9, 0.005)
    best = None
    for t in ts:
        r, walls = 0.0, set()
        for d, s in items:
            v = d + s * t
            a, b = abs(v), abs(v - size)
            if a <= b:
                r += a
                walls.add(0)
            else:
                r += b
                walls.add(1)
        if best is None or r < best[0]:
            best = (r, float(t), len(walls))
    return best


def fit_rectangle(lines, w, h, step_deg=0.5):
    """Field = R(theta) * spin_frame + t, with the robot inside the field.

    Every observed line must land on one of the four field walls; the trial
    heading is accepted only if it makes all normals axis-aligned, and the
    translation then has to place the robot inside the rectangle.
    """
    best = None
    for i in range(int(round(180.0 / step_deg))):
        th0 = math.radians(i * step_deg)
        for q in range(4):
            th = th0 + q * math.pi / 2.0
            c, s = math.cos(th), math.sin(th)
            mis, xl, yl = 0.0, [], []
            for L in lines:
                n = L['n']
                nx, ny = c * n[0] - s * n[1], s * n[0] + c * n[1]
                ang = math.atan2(ny, nx)
                k = round(ang / (math.pi / 2.0)) * (math.pi / 2.0)
                e = abs(wrap(ang - k))
                mis += L['beams'] * e
                if e > math.radians(6.0):
                    continue
                if abs(nx) > abs(ny):
                    xl.append((L['d'], nx))
                else:
                    yl.append((L['d'], ny))
            if not xl or not yl:
                continue
            rx, tx, wx = _best_translation(xl, w)
            ry, ty, wy = _best_translation(yl, h)
            if wx < 2:
                rx += 0.05
            if wy < 2:
                ry += 0.05
            score = mis + 8.0 * (rx + ry)
            if best is None or score < best[0]:
                best = (score, th, tx, ty, rx, ry, wx, wy)
    if best is None:
        return None
    score, th, tx, ty, rx, ry, wx, wy = best
    return {'err': float(rx + ry), 'theta': th, 't': (float(tx), float(ty)),
            'score': float(score), 'walls_found': (wx, wy)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--wz', type=float, default=0.35)
    ap.add_argument('--field', type=float, nargs=2, default=[W, H])
    ap.add_argument('--publish', action='store_true')
    ap.add_argument('--out', default='/tmp/localize.json')
    args = ap.parse_args()

    rclpy.init()
    node = Localizer()
    print('localize: starting a full turn at %.2f rad/s' % args.wz, flush=True)
    for _ in range(30):                      # wait for the first odom + scan
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.yaw is not None and node.frames:
            break
    if node.yaw is None:
        print('localize: no /odom_raw, nothing to do')
        return

    start_yaw = node.yaw
    last, turned, shown = start_yaw, 0.0, 0.0
    while turned < 2.0 * math.pi + 0.30:
        drive(0.0, 0.0, args.wz)
        rclpy.spin_once(node, timeout_sec=0.06)
        if node.yaw is None:
            continue
        turned += abs(wrap(node.yaw - last))
        last = node.yaw
        if turned - shown > 1.2:
            shown = turned
            print('localize: turned %5.0f deg, %d scans merged'
                  % (math.degrees(turned), len(node.frames)), flush=True)
    drive(0.0, 0.0, 0.0)
    for _ in range(30):
        drive(0.0, 0.0, 0.0)
        rclpy.spin_once(node, timeout_sec=0.02)
    print('localize: turn done, %.0f deg, %d scans' % (math.degrees(turned), len(node.frames)),
          flush=True)

    # express every scan in the frame the chassis had when the turn started
    xs, ys = [], []
    for f in node.frames:
        d = wrap(f['yaw'] - start_yaw)
        a = f['a'] + d
        xs.append(f['r'] * np.cos(a))
        ys.append(f['r'] * np.sin(a))
    px, py = np.concatenate(xs), np.concatenate(ys)
    print('localize: %d points in the merged turn' % len(px), flush=True)

    segs = segments(px, py)
    print('localize: %d straight segments survived the line test' % len(segs), flush=True)
    for s in segs[:12]:
        print('  normal %+7.1f deg  offset %.3f m  %4d beams  rms %.3f'
              % (s['ang'], s['d'], s['beams'], s['rms']), flush=True)

    mask = np.zeros(len(px), dtype=bool)
    for s in segs:
        mask |= np.abs(s['n'][0] * px + s['n'][1] * py - s['d']) < 0.03
    if mask.sum() < 60:
        print('localize: only %d points on long lines, not trusting a fit' % mask.sum())
        return
    fx = fit_rectangle(px[mask], py[mask], args.field[0], args.field[1])
    th, (tx, ty) = fx['theta'], fx['t']
    ok = fx['err'] < 0.12
    print('', flush=True)
    print('=== where the robot is, in field coordinates ===', flush=True)
    print('  x = %+.3f m   y = %+.3f m   yaw = %+.1f deg'
          % (tx, ty, math.degrees(th)), flush=True)
    print('  measured span %.3f x %.3f m, blueprint %.3f x %.3f m'
          % (fx['span'][0], fx['span'][1], args.field[0], args.field[1]), flush=True)
    print('  fit error %.3f m  ->  %s' % (fx['err'], 'OK' if ok else 'POOR, do not trust'),
          flush=True)

    with io.open(args.out, 'w', encoding='utf-8', newline='\n') as fh:
        json.dump({'pose': [tx, ty, th], 'fit': fx['err'],
                   'n_points': int(mask.sum()), 'span': fx['span'],
                   'segments': [{'ang': s['ang'], 'd': s['d'], 'beams': s['beams'],
                                 'rms': s['rms']} for s in segs]}, fh, indent=1)
    print('localize: wrote %s' % args.out, flush=True)

    if args.publish and ok:
        p = telemetry()['odom']
        c, s = math.cos(th), math.sin(th)
        ox = c * p['x'] - s * p['y'] + tx
        oy = s * p['x'] + c * p['y'] + ty
        br = TransformBroadcaster(node)
        print('localize: publishing map->odom (%.3f, %.3f, %.1f deg)'
              % (ox, oy, math.degrees(th)), flush=True)
        while rclpy.ok():
            t = TransformStamped()
            t.header.stamp = node.get_clock().now().to_msg()
            t.header.frame_id = 'map'
            t.child_frame_id = 'odom'
            t.transform.translation.x = float(ox)
            t.transform.translation.y = float(oy)
            t.transform.rotation.z = math.sin(th / 2.0)
            t.transform.rotation.w = math.cos(th / 2.0)
            br.sendTransform(t)
            rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
