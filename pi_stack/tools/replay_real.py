#!/usr/bin/env python3
"""Render an mp4 replay of a real bench run from the logs it left behind.

    python3 replay_real.py pose.csv game_manager.log [--monitor monitor.csv]
                          [--out replay.mp4] [--fps 15]

The pose file is what pose_log.py writes on the Pi (t,x,y,yaw at ~50 Hz), the
log is game_manager.log, and the optional monitor.csv is bench_monitor.py's
0.5 s record (it carries the lift state and the commanded velocity).
"""
import argparse
import csv
import bisect
import math
import os
import re
import shutil
import subprocess
import tempfile

from PIL import Image, ImageDraw, ImageFont

W, H = 1280, 720
FIELD_W, FIELD_H = 3.02, 2.00
X0, Y0 = 150, 56
SCALE = 320.0                      # px per metre
RACKS = {'A': (1.334, 0.321), 'B': (1.935, 1.610),
         'C': (1.135, 1.460), 'D': (1.835, 0.621)}
RDX, RDY = 0.14, 0.35
SLOTS = [(0.20, 0.52), (0.20, 1.48), (0.55, 0.52), (0.55, 1.48)]
CHASSIS = (0.229, 0.189)           # CAR CAD, 2026-11-18

SEG_COLOUR = {
    'DRIVE_TO_RACK': (46, 110, 200),
    'DOCK_RACK': (232, 150, 20),
    'DRIVE_TO_DEST': (36, 150, 90),
    'DOCK_SLOT': (200, 50, 50),
}


def sx(x):
    return X0 + x * SCALE


def sy(y):
    return Y0 + (FIELD_H - y) * SCALE


def load_pose(path):
    rows = []
    with open(path, newline='') as f:
        for r in csv.DictReader(f):
            try:
                rows.append((float(r['t']), float(r['x']), float(r['y']), float(r['yaw'])))
            except (KeyError, ValueError):
                continue
    rows.sort(key=lambda r: r[0])
    return rows


LOG_RE = re.compile(r'\[(\d+\.\d+)\].*?game_manager\]:\s*(.*)')


def load_log(path):
    """[(t, msg)] from game_manager.log, plus the state timeline."""
    events, states = [], []
    for line in open(path, encoding='utf-8', errors='replace'):
        m = LOG_RE.search(line)
        if not m:
            continue
        t, msg = float(m.group(1)), m.group(2).strip()
        events.append((t, msg))
        if msg.startswith('state -> '):
            states.append((t, msg[len('state -> '):]))
        elif msg.startswith('rack QR confirmed:'):
            states.append((t, 'WAIT_RACK_QR'))
    return events, states


def load_monitor(path):
    rows = []
    if not path or not os.path.exists(path):
        return rows
    with open(path, newline='', encoding='utf-8', errors='replace') as f:
        for r in csv.DictReader(f):
            try:
                rows.append((float(r['t']), r.get('lift', '') or '',
                             float(r['vx_cmd'] or 0), float(r['vy_cmd'] or 0),
                             float(r['wz_cmd'] or 0),
                             float(r['x'] or 0), float(r['y'] or 0)))
            except (KeyError, ValueError):
                continue
    rows.sort(key=lambda r: r[0])
    return rows


def state_at(states, t, default='WAIT_START'):
    i = bisect.bisect_right([s[0] for s in states], t) - 1
    return states[i][1] if i >= 0 else default


def delivered_at(events, t):
    n = 0
    for et, msg in events:
        if et > t:
            break
        m = re.match(r'shipment delivered \((\d+) total', msg)
        if m:
            n = int(m.group(1))
    return n


def font(size, bold=False):
    for name in (('arialbd.ttf', 'arial.ttf') if bold else ('arial.ttf',)):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    return ImageFont.load_default()


def rack_timeline(log):
    """When each rack leaves its stand and where it is put down.

    The static field drawing shows all four racks for ever, which makes a picked
    rack look like the robot is standing inside it.  Reading the log lets the
    replay hide a rack once it is on the plate and show it at its slot after.
    """
    up, slot_of = {}, {}
    picked, slot, order = [], {}, []
    for line in open(log, encoding='utf-8', errors='replace'):
        m = re.search(r'\[([0-9.]+)\].*?: (.*)', line)
        if not m:
            continue
        t, msg = float(m.group(1)), m.group(2)
        q = re.search(r'rack QR confirmed: RACK([A-D])', msg)
        if q:
            up[q.group(1)] = t
            order.append(q.group(1))
        d = re.search(r'drop slot (\d) at \(([0-9.]+), ([0-9.]+)\)', msg)
        if d:
            slot[int(d.group(1)) - 1] = (float(d.group(2)), float(d.group(3)))
    for i, letter in enumerate(order):
        if i in slot:
            slot_of[letter] = slot[i]
    return up, slot_of


def draw_racks(d, t, up, slot_of, held=None):
    """Four legs plus a faint top plate, not a solid box.

    A rack is a portal frame: the robot drives in between the front legs until the
    plate is under it.  Drawing the bounding box made that legal docking look like
    a collision in the replay, so only the legs are drawn solid.
    """
    for name, (cx, cy) in RACKS.items():
        if name in up and t >= up[name]:
            where = slot_of.get(name)
            if where is None:
                continue                      # on the plate, drawn separately
            cx, cy = where
            col = (120, 165, 120)
        else:
            col = (206, 154, 40)
        if held == name:
            col = (232, 200, 140)             # being docked: the frame is around us
        # top plate: light outline only
        d.rectangle([sx(cx - RDX / 2), sy(cy + RDY / 2),
                     sx(cx + RDX / 2), sy(cy - RDY / 2)],
                    outline=tuple(min(255, c + 45) for c in col), width=1)
        # four legs, 20 mm square
        for lx in (-1, 1):
            for ly in (-1, 1):
                px_ = cx + lx * (RDX / 2 - 0.01)
                py_ = cy + ly * (RDY / 2 - 0.01)
                d.rectangle([sx(px_ - 0.01), sy(py_ + 0.01),
                             sx(px_ + 0.01), sy(py_ - 0.01)],
                            fill=col, outline=col)
        d.text((sx(cx) - 5, sy(cy) - 9), name, font=font(15, True), fill=col)


def draw_field(d):
    d.rectangle([0, 0, W, H], fill=(250, 250, 248))
    # playing area
    d.rectangle([sx(0), sy(FIELD_H), sx(FIELD_W), sy(0)], outline=(90, 60, 40), width=6)
    # destination zone (x 0..0.8, y 0.3..1.7)
    d.rectangle([sx(0), sy(1.70), sx(0.80), sy(0.30)], outline=(120, 170, 120), width=3)
    d.text((sx(0.03), sy(1.65)), 'DESTINATION', font=font(16), fill=(80, 130, 80))
    # start zone (x 2.42..3.02, y 0.6..1.4)
    d.rectangle([sx(2.42), sy(1.40), sx(3.02), sy(0.60)], outline=(120, 150, 200), width=3)
    d.text((sx(2.50), sy(1.36)), 'START', font=font(16), fill=(80, 110, 170))
    for i, (cx, cy) in enumerate(SLOTS, 1):
        r = 7
        d.line([sx(cx) - r, sy(cy) - r, sx(cx) + r, sy(cy) + r], fill=(150, 150, 150), width=2)
        d.line([sx(cx) - r, sy(cy) + r, sx(cx) + r, sy(cy) - r], fill=(150, 150, 150), width=2)
        d.text((sx(cx) + 8, sy(cy) - 7), str(i), font=font(13), fill=(140, 140, 140))


def draw_robot(d, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    hl, hw = CHASSIS[0] / 2, CHASSIS[1] / 2
    pts = []
    for dx, dy in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw)):
        wx = x + dx * c - dy * s
        wy = y + dx * s + dy * c
        pts.append((sx(wx), sy(wy)))
    d.polygon(pts, fill=(60, 60, 64), outline=(20, 20, 20))
    d.line([sx(x), sy(y), sx(x + hl * 1.6 * c), sy(y + hl * 1.6 * s)], fill=(230, 40, 40), width=4)


CARRY_STATES = ('LIFT_UP', 'DRIVE_TO_DEST', 'DOCK_SLOT', 'LIFT_DOWN')
RACKS = {'A': (1.334, 0.321), 'B': (1.935, 1.610),
         'C': (1.135, 1.460), 'D': (1.835, 0.621)}
RACK_HX, RACK_HY = 0.07, 0.175
PLATE_TO_CENTER = 0.074
PLATE_HX, PLATE_HY = 0.075, 0.180


def draw_plate(d, x, y, yaw, carrying):
    """The rack rides on the plate: draw it next to the nearest standing rack."""
    if not carrying:
        return None
    c, s = math.cos(yaw), math.sin(yaw)
    px = x + PLATE_TO_CENTER * c
    py = y + PLATE_TO_CENTER * s
    pts = []
    for dx, dy in ((PLATE_HX, PLATE_HY), (PLATE_HX, -PLATE_HY),
                   (-PLATE_HX, -PLATE_HY), (-PLATE_HX, PLATE_HY)):
        wx = px + dx * c - dy * s
        wy = py + dx * s + dy * c
        pts.append((sx(wx), sy(wy)))
    d.polygon(pts, fill=(214, 168, 60), outline=(120, 90, 20))
    best = (9.9, None)
    for k, (cx, cy) in RACKS.items():
        if math.hypot(cx - x, cy - y) < 0.32:
            continue
        dx = abs(px - cx) - (PLATE_HX + RACK_HX)
        dy = abs(py - cy) - (PLATE_HY + RACK_HY)
        g = (max(dx, dy) if (dx <= 0 or dy <= 0)
             else math.hypot(dx, dy))
        if g < best[0]:
            best = (g, k)
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('pose')
    ap.add_argument('log')
    ap.add_argument('--monitor')
    ap.add_argument('--out', default='replay.mp4')
    ap.add_argument('--fps', type=int, default=15)
    args = ap.parse_args()

    pose = load_pose(args.pose)
    if not pose:
        raise SystemExit('no pose samples')
    events, states = load_log(args.log)
    up_at, slot_of = rack_timeline(args.log)
    mon = load_monitor(args.monitor)
    # bench_monitor starts before the mission, so its t=0 is not the first pose:
    # shift it onto the pose clock by matching its first position.
    off = 0.0
    if mon:
        mt, mx, my = mon[0][0], mon[0][5], mon[0][6]
        best = (9.9, 0.0)
        for pt, px, py, _yaw in pose:
            d = math.hypot(px - mx, py - my)
            if d < best[0]:
                best = (d, pt - mt)
        off = best[1]
    mon_t = [m[0] + off for m in mon]

    t0, t1 = pose[0][0], pose[-1][0]
    pose_t = [p[0] for p in pose]
    n = int((t1 - t0) * args.fps) + 1

    tmp = tempfile.mkdtemp(prefix='replay_')
    f_big, f_small = font(22, True), font(15)
    trail = []
    for k in range(n):
        t = t0 + k / float(args.fps)
        i = min(bisect.bisect_right(pose_t, t) - 1, len(pose) - 1)
        _, x, y, yaw = pose[max(0, i)]
        trail.append((x, y, state_at(states, t)))

        img = Image.new('RGB', (W, H), (255, 255, 255))
        d = ImageDraw.Draw(img)
        draw_field(d)
        st_now = state_at(states, t)
        held = None
        if st_now in ('DOCK_RACK', 'LIFT_UP', 'DRIVE_TO_DEST', 'DOCK_SLOT', 'LIFT_DOWN'):
            picked = [(v, kk) for kk, v in up_at.items() if v <= t]
            held = max(picked)[1] if picked else None
        draw_racks(d, t, up_at, slot_of, held=held)

        for j in range(1, len(trail)):
            seg = trail[j][2]
            d.line([sx(trail[j - 1][0]), sy(trail[j - 1][1]),
                    sx(trail[j][0]), sy(trail[j][1])],
                   fill=SEG_COLOUR.get(seg, (170, 170, 170)), width=3)

        st = state_at(states, t)
        lift = ''
        cmd = (0.0, 0.0, 0.0)
        if mon:
            j = bisect.bisect_right(mon_t, t - t0) - 1
            if j >= 0:
                _, lift, vx, vy, wz = mon[j][:5]
                cmd = (vx, vy, wz)
        # A rack is on the plate from LIFT_UP until the next LIFT_DOWN; the
        # lift command is the most reliable witness of that.
        carrying = st in CARRY_STATES
        draw_robot(d, x, y, yaw)
        plate = draw_plate(d, x, y, yaw, carrying)
        d.rectangle([0, 0, W, 62], fill=(255, 255, 255))
        d.text((16, 9), 'DASE7503 bench replay', font=f_big, fill=(30, 30, 30))
        d.text((330, 13), 't = %6.1f s' % (t - t0), font=f_small, fill=(60, 60, 60))
        d.text((470, 13), 'state  %s' % st, font=f_small, fill=(30, 30, 30))
        d.text((700, 13), 'delivered %d/4' % delivered_at(events, t), font=f_small, fill=(30, 30, 30))
        d.text((830, 13), 'lift %s' % (lift or '-'), font=f_small, fill=(30, 30, 30))
        d.text((950, 13), 'cmd  %+.2f %+.2f %+.2f' % cmd, font=f_small, fill=(90, 90, 90))
        if plate is not None:
            gap, near = plate
            col = ((200, 30, 30) if gap < 0.02 else
                   (200, 120, 0) if gap < 0.06 else (20, 120, 20))
            d.text((330, 36), 'rack on the plate: gap %+.3f m to %s'
                             % (gap, near or 'nothing'),
                   font=f_small, fill=col)
        d.text((16, H - 30), 'blue = to rack   orange = dock   green = carry   red = drop'
                             '   gold box = rack on the plate',
               font=f_small, fill=(120, 120, 120))

        img.save(os.path.join(tmp, 'f%05d.png' % k))

    ff = shutil.which('ffmpeg')
    if not ff:
        raise SystemExit('frames in %s (no ffmpeg on PATH)' % tmp)
    subprocess.run([ff, '-y', '-loglevel', 'error', '-framerate', str(args.fps),
                    '-i', os.path.join(tmp, 'f%05d.png'), '-c:v', 'libx264',
                    '-pix_fmt', 'yuv420p', '-crf', '20', args.out], check=True)
    shutil.rmtree(tmp, ignore_errors=True)
    print('wrote %s (%d frames, %.1f s)' % (args.out, n, t1 - t0))


if __name__ == '__main__':
    main()
