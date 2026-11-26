#!/usr/bin/env python3
"""One scan in FIELD coordinates, with the lines the solver actually fits.

    pad_pic.py OUT PX PY YAW

Draws, all to scale:
  * the scoring rectangle (3.02 x 2.00) in black
  * the barrier model the solver fits against (MODEL) in slate blue
  * every scan point, upside-down flip applied inside the mount rotation,
    moved into the field with the given pose
  * the straight segments the solver extracts, extended across the canvas and
    labelled with the wall they would be taken for and the error against it
  * the chassis footprint at the given pose, the START mat, the four racks,
    the two 12 cm posts

Reading the picture: if a labelled line does not sit on the blue rectangle,
the solver is locking onto something that is not a barrier -- and its pose will
be off by exactly that distance.

Nothing is driven; it only reads /scan.
"""
import math
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from PIL import Image, ImageDraw

FIELD = (3.02, 2.00)
MODEL = (0.00, 0.00, 3.02, 2.00)        # the barriers stand on the scoring edge
MOUNT = (0.130, -0.040, math.radians(96.0))
HX, HY = 0.1144, 0.0945                 # chassis half sizes
RACK = (0.10, 0.18)                     # rack half sizes
RACKS = {'A': (1.119, 0.519), 'B': (1.817, 1.366),
         'C': (1.314, 1.695), 'D': (1.922, 0.368)}
POSTS = {'START': (2.46, 0.64), 'END': (0.76, 0.34)}
PAD = (2.72, 1.00, 180.0)               # nominal pad pose
MAT = (2.72, 1.00, 0.60, 0.80)          # mat centre + size
R_MIN, R_MAX = 0.25, 3.60

SEG_JUMP = 0.16     # metres between neighbours inside one segment
SEG_GAP = 3.0       # degrees of empty angle that ends a segment
LINE_RMS = 0.022
LINE_MIN_PTS = 24
LINE_MIN_LEN = 0.32
KEEP_LINES = 5

SCALE = 300
PADPX = 120

COLOURS = [(200, 40, 40), (30, 120, 200), (150, 40, 150), (0, 140, 140), (190, 120, 0)]


def collect(seconds=3.0):
    rclpy.init()
    node = Node('pad_pic')
    frames = []

    def on_scan(msg):
        frames.append((msg.angle_min, msg.angle_increment, list(msg.ranges)))

    node.create_subscription(LaserScan, '/scan', on_scan, 10)
    t_end = node.get_clock().now().nanoseconds / 1e9 + seconds
    while node.get_clock().now().nanoseconds / 1e9 < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    return frames


def to_base(frame):
    """Scan -> chassis frame. The sensor hangs upside down, so its y is flipped
    after the mount rotation (this order is the one that lines the scan up with
    the field; flipping the raw ray instead tilted every row by 5 deg)."""
    a0, inc, ranges = frame
    tx, ty, psi = MOUNT
    c, s = math.cos(psi), math.sin(psi)
    out = []
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or not (R_MIN <= r <= R_MAX):
            continue
        a = a0 + i * inc
        px, py = r * math.cos(a), r * math.sin(a)
        bx = c * px - s * py + tx
        by = s * px + c * py + ty
        out.append((bx, -by))
    return out


def split_segments(pts):
    """Group consecutive points, allowing small gaps in angle and distance."""
    if len(pts) < 2:
        return []
    ang = [math.atan2(y, x) for x, y in pts]
    order = sorted(range(len(pts)), key=lambda i: ang[i])
    runs, cur = [], [order[0]]
    for k in range(1, len(order)):
        i, j = order[k], order[k - 1]
        da = math.degrees(ang[i] - ang[j])
        d = math.hypot(pts[i][0] - pts[j][0], pts[i][1] - pts[j][1])
        if da > SEG_GAP or d > SEG_JUMP:
            runs.append(cur)
            cur = []
        cur.append(i)
    runs.append(cur)
    # the last run may continue over -pi/+pi
    if len(runs) > 2:
        first, last = runs[0], runs[-1]
        if math.degrees(abs(ang[first[0]] - ang[last[-1]])) < SEG_GAP:
            d = math.hypot(pts[first[0]][0] - pts[last[-1]][0],
                           pts[first[0]][1] - pts[last[-1]][1])
            if d < SEG_JUMP:
                runs[0] = last + first
                runs.pop()
    return [[pts[i] for i in run] for run in runs]


def fit_line(run):
    """Total least squares -> (normal, d, length, rms), n.p + d = 0, |n| = 1."""
    p = np.array(run, dtype=float)
    c = p.mean(axis=0)
    u, sv, vt = np.linalg.svd(p - c)
    n = vt[1] / np.linalg.norm(vt[1])
    d = -float(n @ c)
    t = np.array([-n[1], n[0]])
    proj = (p - c) @ t
    length = float(proj.max() - proj.min())
    rms = float(np.sqrt(np.mean(((p - c) @ n) ** 2)))
    return n, d, length, rms


def best_lines(pts):
    out = []
    for run in split_segments(pts):
        if len(run) < LINE_MIN_PTS:
            continue
        n, d, length, rms = fit_line(run)
        if rms > LINE_RMS or length < LINE_MIN_LEN:
            continue
        out.append((n, d, length, rms))
    out.sort(key=lambda t: -t[2])
    return out[:KEEP_LINES]


def main():
    argv = [a for a in sys.argv[1:] if not a.startswith('--')]
    flags = [a for a in sys.argv[1:] if a.startswith('--')]
    out = argv[0] if len(argv) > 0 else '/tmp/pad_pic.png'
    px = float(argv[1]) if len(argv) > 1 else PAD[0]
    py = float(argv[2]) if len(argv) > 2 else PAD[1]
    pyaw = math.radians(float(argv[3]) if len(argv) > 3 else PAD[2])
    csv_out = None
    for i, a in enumerate(sys.argv):
        if a == '--csv-out' and i + 1 < len(sys.argv):
            csv_out = sys.argv[i + 1]

    frames = collect(3.0)
    if not frames:
        print('pad_pic: no scans on /scan')
        return
    a0, inc, ranges = frames[len(frames) // 2]
    if csv_out:
        # keep the raw frame: every plot is derived from it, so saving it is what
        # makes a picture re-drawable after the convention changes
        with open(csv_out, 'w', encoding='utf-8') as fh:
            fh.write('deg,r\n')
            for i, r in enumerate(ranges):
                if math.isfinite(r):
                    fh.write('%.3f,%.4f\n' % (math.degrees(a0 + i * inc), r))
        print('raw frame saved to', csv_out)
    base = to_base(frames[len(frames) // 2])
    lines = best_lines(base)

    cf, sf = math.cos(pyaw), math.sin(pyaw)
    field = [(px + cf * bx - sf * by, py + sf * bx + cf * by) for bx, by in base]

    x0, y0, w, h = MODEL
    W, H = FIELD
    iw = int(W * SCALE) + 2 * PADPX
    ih = int(H * SCALE) + 2 * PADPX

    def sx(x):
        return PADPX + x * SCALE

    def sy(y):
        return ih - PADPX - y * SCALE

    img = Image.new('RGB', (iw, ih + 62), (250, 250, 248))
    d = ImageDraw.Draw(img)

    for i in range(-1, 8):
        g = i * 0.5
        d.line([(sx(g), sy(-1)), (sx(g), sy(3))], fill=(226, 226, 222))
        d.line([(sx(-1), sy(g)), (sx(4), sy(g))], fill=(226, 226, 222))

    d.rectangle([sx(0), sy(H), sx(W), sy(0)], outline=(20, 20, 20), width=2)
    d.rectangle([sx(x0), sy(y0 + h), sx(x0 + w), sy(y0)], outline=(70, 90, 150), width=2)
    d.text((sx(x0) + 4, sy(y0 + h) - 14), 'barrier model', fill=(70, 90, 150))
    d.text((sx(0.06), sy(0.10)), 'scoring rectangle 3.02 x 2.00', fill=(30, 30, 30))

    mx, my, mw, mh = MAT
    d.rectangle([sx(mx - mw / 2), sy(my + mh / 2), sx(mx + mw / 2), sy(my - mh / 2)],
                outline=(40, 90, 200), width=2)
    d.text((sx(mx - mw / 2), sy(my + mh / 2) - 13), 'START mat', fill=(40, 90, 200))

    for name, (rx, ry) in RACKS.items():
        d.rectangle([sx(rx - RACK[0]), sy(ry + RACK[1]), sx(rx + RACK[0]), sy(ry - RACK[1])],
                    outline=(200, 120, 40), width=1)
        d.text((sx(rx) + 5, sy(ry) - 5), name, fill=(200, 120, 40))
    for name, (qx, qy) in POSTS.items():
        d.rectangle([sx(qx - 0.06), sy(qy + 0.06), sx(qx + 0.06), sy(qy - 0.06)],
                    outline=(140, 60, 160), width=1)
        d.text((sx(qx) + 6, sy(qy) + 2), name, fill=(140, 60, 160))

    for fx, fy in field:
        d.ellipse([sx(fx) - 1.6, sy(fy) - 1.6, sx(fx) + 1.6, sy(fy) + 1.6],
                  fill=(20, 130, 60))

    # the fitted lines, extended across the canvas, in field coordinates
    walls = [('west', -1.0, 0.0, -x0), ('east', 1.0, 0.0, x0 + w),
             ('south', 0.0, -1.0, -y0), ('north', 0.0, 1.0, y0 + h)]
    notes = []
    for k, (nb, db, length, rms) in enumerate(lines):
        nfx = cf * nb[0] - sf * nb[1]
        nfy = sf * nb[0] + cf * nb[1]
        kf = db - (nfx * px + nfy * py)
        # perpendicular distance from the chassis centre to this line
        dist = abs(nf * (0.0, 0.0) + 0.0) if False else abs(nfx * px + nfy * py + kf)
        name, best_err, best_val = '-', 1e9, 0.0
        for wn, wnx, wny, wd in walls:
            if abs(abs(nfx * wnx + nfy * wny) - 1.0) > 0.25:
                continue                       # not parallel to that wall
            s = 1.0 if (nfx * wnx + nfy * wny) > 0 else -1.0
            off = abs(kf * s - wd)             # both in the wall's own convention
            if off < best_err:
                best_err, name = off, wn
        # how far the model wall would be from the chassis, for the same side
        wall_dist = {'west': px - x0, 'east': x0 + w - px,
                     'south': py - y0, 'north': y0 + h - py}.get(name, 0.0)
        col = COLOURS[k % len(COLOURS)]
        # draw the line itself: foot of the perpendicular from the chassis, then
        # extend along the line direction -- a tilted line is not x=const/y=const
        foot = (px - (nfx * px + nfy * py + kf) * nfx,
                py - (nfx * px + nfy * py + kf) * nfy)
        tdir = (-nfy, nfx)
        a = (foot[0] - 4.0 * tdir[0], foot[1] - 4.0 * tdir[1])
        b = (foot[0] + 4.0 * tdir[0], foot[1] + 4.0 * tdir[1])
        d.line([(sx(a[0]), sy(a[1])), (sx(b[0]), sy(b[1]))], fill=col, width=2)
        label = 'L%d %.2fm  d=%.2f (barrier %s is %.2f)' % (
            k + 1, length, dist, name, wall_dist)
        lx = max(-0.10, min(W - 0.60, foot[0]))
        d.text((sx(lx) + 4, sy(foot[1]) + 4), label, fill=col)
        notes.append('L%d  %.2f m  rms %.3f  %.2f m from the chassis'
                     '  (the %s barrier would be %.2f m)'
                     % (k + 1, length, rms, dist, name, wall_dist))

    def footprint(cx, cy, yaw, colour, label):
        c, s = math.cos(yaw), math.sin(yaw)
        pts = []
        for dx, dy in ((HX, HY), (-HX, HY), (-HX, -HY), (HX, -HY)):
            pts.append((sx(cx + c * dx - s * dy), sy(cy + s * dx + c * dy)))
        d.line(pts + [pts[0]], fill=colour, width=2)
        d.line([(sx(cx), sy(cy)), (sx(cx + 0.30 * c), sy(cy + 0.30 * s))], fill=colour, width=3)
        d.text((sx(cx) + 8, sy(cy) + 6), label, fill=colour)

    footprint(PAD[0], PAD[1], math.radians(PAD[2]), (120, 120, 200), 'pad nominal')

    head = ['pose used for this picture (%.2f, %.2f, %+.0f deg)' % (px, py, math.degrees(pyaw)),
            'barrier model x0 %.2f y0 %.2f w %.2f h %.2f' % (x0, y0, w, h)]
    for i, txt in enumerate(head + notes):
        d.text((8, ih + 4 + i * 11), txt, fill=(20, 20, 20))

    img.save(out)
    print('\n'.join(head + notes))


if __name__ == '__main__':
    main()
