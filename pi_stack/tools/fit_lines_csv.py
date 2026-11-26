#!/usr/bin/env python3
"""Fit straight lines to a SAVED scan and print them in the chassis frame.

    python3 fit_lines_csv.py stab_3.csv [--mount-yaw 90] [--no-mirror]

No ROS, no prior, no gating: this is the raw evidence.  Each line is reported as
length / angle / distance from the chassis centre, plus the pose it would imply
if that line were one of the four barriers.
"""
import argparse
import math

import numpy as np

MOUNT = (0.130, -0.040, math.radians(90.0))
SEG_JUMP, SEG_GAP = 0.18, math.radians(3.0)
LINE_RMS, LINE_MIN_PTS, LINE_MIN_LEN = 0.025, 20, 0.35


def load(path):
    rows = []
    with open(path, encoding='utf-8') as fh:
        for line in fh:
            p = line.strip().split(',')
            if len(p) < 2 or p[0] == 'deg':
                continue
            try:
                a = float(p[0])
                vals = [float(v) for v in p[1:] if v.strip() != '']
            except ValueError:
                continue
            if vals:
                rows.append((math.radians(a), float(np.median(vals))))
    return rows


def to_base(rows, mirror=True, mount=MOUNT):
    tx, ty, psi = mount
    c, s = math.cos(psi), math.sin(psi)
    out = []
    for a, r in rows:
        if not (0.25 <= r <= 3.60):
            continue
        px, py = r * math.cos(a), r * math.sin(a)
        bx = c * px - s * py + tx
        by = s * px + c * py + ty
        if mirror:
            by = -by
        out.append((bx, by, math.atan2(by - ty, bx - tx)))
    if mirror:
        out.reverse()
    return out


def segments(pts):
    if not pts:
        return []
    groups = [[pts[0]]]
    for prev, cur in zip(pts, pts[1:]):
        jump = math.hypot(cur[0] - prev[0], cur[1] - prev[1])
        if jump > SEG_JUMP or abs(cur[2] - prev[2]) > SEG_GAP:
            groups.append([])
        groups[-1].append(cur)
    return [g for g in groups if len(g) >= 3]


def fit(group):
    ax = np.array([p[0] for p in group])
    ay = np.array([p[1] for p in group])
    mean = np.array([ax.mean(), ay.mean()])
    u, sv, vt = np.linalg.svd(np.column_stack([ax - mean[0], ay - mean[1]]), full_matrices=False)
    direction = vt[0]
    normal = np.array([-direction[1], direction[0]])
    resid = np.abs((ax - mean[0]) * normal[0] + (ay - mean[1]) * normal[1])
    rms = float(np.sqrt((resid ** 2).mean()))
    span = float(np.hypot(ax.max() - ax.min(), ay.max() - ay.min()))
    d = float(normal @ mean)
    ang = math.degrees(math.atan2(direction[1], direction[0]))
    return normal, d, span, rms, ang


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv')
    ap.add_argument('--mount-yaw', type=float, default=90.0)
    ap.add_argument('--no-mirror', dest='mirror', action='store_false')
    ap.add_argument('--x0', type=float, default=0.0)
    ap.add_argument('--y0', type=float, default=0.0)
    ap.add_argument('--w', type=float, default=3.02)
    ap.add_argument('--h', type=float, default=2.00)
    args = ap.parse_args()
    mount = (MOUNT[0], MOUNT[1], math.radians(args.mount_yaw))

    pts = to_base(load(args.csv), mirror=args.mirror, mount=mount)
    print('points %d' % len(pts))
    lines = []
    for g in segments(pts):
        n, d, span, rms, ang = fit(g)
        if span >= LINE_MIN_LEN and rms <= LINE_RMS and len(g) >= LINE_MIN_PTS:
            lines.append((span, n, d, rms, ang))
    lines.sort(reverse=True, key=lambda t: t[0])
    print('%-6s %-8s %-9s %-9s %-9s' % ('len', 'angle', 'rms', 'dist', 'as south y=?'))
    for span, n, d, rms, ang in lines:
        # a line with normal (nx, ny) at distance d means: nx*x + ny*y = d (in the
        # chassis frame).  Turning it into a field line needs the pose; here we
        # only report what the chassis itself measures.
        dist = abs(d)
        print('%-6.2f %+8.1f %9.4f %9.3f   %s' % (span, ang, rms, dist, ''))

    if len(lines) >= 2:
        a1, a2 = lines[0][4], lines[1][4]
        diff = (a1 - a2 + 90.0) % 180.0 - 90.0
        print('\ntwo longest lines differ by %+.2f deg (0 = parallel)' % diff)
        print('their normals are %+.2f deg apart (90 = perpendicular)' % abs(diff))
    for span, n, d, rms, ang in lines[:3]:
        print('line len %.2f: normal %+.1f deg, the wall it could be sits %.3f m from the chassis'
              % (span, math.degrees(math.atan2(n[1], n[0])), abs(d)))


if __name__ == '__main__':
    main()
