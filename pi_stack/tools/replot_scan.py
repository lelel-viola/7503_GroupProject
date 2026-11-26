#!/usr/bin/env python3
"""Re-draw a SAVED scan with a chosen mount convention and pose.

    replot_scan.py CSV OUT [PX PY YAW] [--no-mirror] [--csv-out NEW.csv]

Why: every picture so far was computed from (ranges, mount, flip, pose), but the
ranges were never kept, so a picture could not be re-derived when the convention
changed. This script plus `pad_pic.py --csv-out` close that hole: a frame saved
once can be re-drawn any number of ways, car or no car.

Reads the two CSV shapes in this project:
    spin map frames:  odom_x,odom_y   with a per-frame marker "== frame"
    scan dumps:       deg,r

Nothing is driven; it only reads the file and writes a PNG.
"""
import csv
import math
import sys

from PIL import Image, ImageDraw

MOUNT = (0.130, -0.040, math.radians(90.0))   # the field says 90, not 96; see HANDOVER
R_MIN, R_MAX = 0.25, 3.60
FIELD = (3.02, 2.00)
MODEL = (0.00, 0.00, 3.02, 2.00)
RACK = (0.10, 0.18)
RACKS = {'A': (1.119, 0.519), 'B': (1.817, 1.366),
         'C': (1.314, 1.695), 'D': (1.922, 0.368)}
POSTS = {'START': (2.46, 0.64), 'END': (0.76, 0.34)}
HX, HY = 0.1144, 0.0945

SCALE = 300
PADPX = 120


def load(path):
    """Return a list of (deg, r).  Accepts deg,r and deg,r1..rK (K is medianed)."""
    rows = []
    with open(path, 'r', encoding='utf-8', errors='replace') as fh:
        for raw in fh:
            parts = raw.strip().split(',')
            if len(parts) < 2 or parts[0] in ('deg', 'angle_deg'):
                continue
            try:
                a = float(parts[0])
                vals = [float(v) for v in parts[1:] if v.strip() != '']
            except ValueError:
                continue
            if not vals:
                continue
            rows.append((a, sorted(vals)[len(vals) // 2]))
    return rows


def to_base(rows, mirror=True, mount=None):
    tx, ty, psi = mount or MOUNT
    c, s = math.cos(psi), math.sin(psi)
    out = []
    for a_deg, r in rows:
        if not (R_MIN <= r <= R_MAX):
            continue
        a = math.radians(a_deg)
        px, py = r * math.cos(a), r * math.sin(a)
        bx = c * px - s * py + tx
        by = s * px + c * py + ty
        if mirror:
            # the sensor hangs upside down: flip the finished body-frame point
            by = -by
        out.append((bx, by))
    return out


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    flags = [a for a in sys.argv[1:] if a.startswith('--')]
    if len(args) < 2:
        print(__doc__)
        return
    src, out = args[0], args[1]
    px = float(args[2]) if len(args) > 2 else None
    py = float(args[3]) if len(args) > 3 else None
    pyaw = math.radians(float(args[4])) if len(args) > 4 else 0.0
    mirror = '--no-mirror' not in flags
    mount = MOUNT
    for i, a in enumerate(flags):
        if a == '--mount-yaw':
            mount = (MOUNT[0], MOUNT[1], math.radians(float(flags[i + 1])))

    rows = load(src)
    if not rows:
        print('replot_scan: no rows in %s' % src)
        return
    base = to_base(rows, mirror=mirror, mount=mount)
    print('%s: %d rows, %d usable' % (src, len(rows), len(base)))

    field = None
    if px is not None and py is not None:
        cf, sf = math.cos(pyaw), math.sin(pyaw)
        field = [(px + cf * bx - sf * by, py + sf * bx + cf * by) for bx, by in base]

    W, H = FIELD
    iw = int(W * SCALE) + 2 * PADPX
    ih = int(H * SCALE) + 2 * PADPX
    sx = lambda x: PADPX + x * SCALE
    sy = lambda y: ih - PADPX - y * SCALE

    img = Image.new('RGB', (iw, ih + 40), (250, 250, 248))
    d = ImageDraw.Draw(img)
    for i in range(-1, 8):
        g = i * 0.5
        d.line([(sx(g), sy(-1)), (sx(g), sy(3))], fill=(226, 226, 222))
        d.line([(sx(-1), sy(g)), (sx(4), sy(g))], fill=(226, 226, 222))

    x0, y0, w, h = MODEL
    have_pose = field is not None
    if have_pose:
        d.rectangle([sx(0), sy(H), sx(W), sy(0)], outline=(20, 20, 20), width=2)
        d.rectangle([sx(x0), sy(y0 + h), sx(x0 + w), sy(y0)], outline=(70, 90, 150), width=2)
        d.text((sx(x0) + 4, sy(y0 + h) - 14), 'barrier model', fill=(70, 90, 150))
        for name, (rx, ry) in RACKS.items():
            d.rectangle([sx(rx - RACK[0]), sy(ry + RACK[1]),
                         sx(rx + RACK[0]), sy(ry - RACK[1])], outline=(200, 120, 40), width=1)
            d.text((sx(rx) + 5, sy(ry) - 5), name, fill=(200, 120, 40))
        for name, (qx, qy) in POSTS.items():
            d.rectangle([sx(qx - 0.06), sy(qy + 0.06), sx(qx + 0.06), sy(qy - 0.06)],
                        outline=(140, 60, 160), width=1)
            d.text((sx(qx) + 6, sy(qy) + 2), name, fill=(140, 60, 160))
    else:
        # no pose: pure geometry -- chassis at the middle, range rings, no model
        cx, cy = 1.5, 1.0
        for rr in (0.5, 1.0, 1.5, 2.0):
            d.ellipse([sx(cx - rr), sy(cy + rr), sx(cx + rr), sy(cy - rr)],
                      outline=(210, 210, 205), width=1)
            d.text((sx(cx) + 3, sy(cy + rr) - 11), '%.1f m' % rr, fill=(170, 170, 165))

    if field is None:
        # no pose given: chassis at the middle of the canvas, direction = body +x
        for bx, by in base:
            d.ellipse([sx(1.5 + bx) - 1.9, sy(1.0 + by) - 1.9,
                       sx(1.5 + bx) + 1.9, sy(1.0 + by) + 1.9], fill=(20, 130, 60))
        d.rectangle([sx(1.5 - HX), sy(1.0 + HY), sx(1.5 + HX), sy(1.0 - HY)],
                    outline=(200, 30, 30), width=2)
        d.line([(sx(1.5), sy(1.0)), (sx(1.5 + 0.35), sy(1.0))], fill=(200, 30, 30), width=3)
        d.text((sx(1.5 + 0.36), sy(1.0) - 6), '+x (nose)', fill=(200, 30, 30))
        note = 'body frame, chassis at the middle, +x is the nose'
    else:
        for fx, fy in field:
            d.ellipse([sx(fx) - 1.6, sy(fy) - 1.6, sx(fx) + 1.6, sy(fy) + 1.6],
                      fill=(20, 130, 60))
        c, s = math.cos(pyaw), math.sin(pyaw)
        pts = [(sx(px + c * dx - s * dy), sy(py + s * dx + c * dy))
               for dx, dy in ((HX, HY), (-HX, HY), (-HX, -HY), (HX, -HY))]
        d.line(pts + [pts[0]], fill=(200, 30, 30), width=2)
        d.line([(sx(px), sy(py)), (sx(px + 0.30 * c), sy(py + 0.30 * s))],
               fill=(200, 30, 30), width=3)
        note = 'pose (%.2f, %.2f, %+.0f deg)' % (px, py, math.degrees(pyaw))

    d.text((8, ih + 6), '%s   %s   mirror %s' % (src.rsplit('/', 1)[-1].rsplit('\\', 1)[-1],
                                                 note, 'on' if mirror else 'off'),
           fill=(20, 20, 20))
    img.save(out)
    print('wrote', out)


if __name__ == '__main__':
    main()
