#!/usr/bin/env python3
"""Find the pose that best explains a saved /scan frame, with no ROS.

    python3 solve_from_csv.py pad8.csv [--x0 0 --y0 0 --w 3.02 --h 2.00]

Why this exists: lidar_pose needs a prior and refuses when only one axis is
supported, so at the pad (two parallel barriers) it cannot answer at all.  This
does a plain brute-force search over (x, y, yaw) against the four wall lines and
prints the best few poses, so the frame itself can be judged instead of trusted.

Cost = mean, over points, of the distance to the nearest wall, capped at CAP so
that a handful of stray points (a person, a shelf beam) cannot drag the minimum.
"""
import argparse
import math

import numpy as np

MOUNT_X, MOUNT_Y, MOUNT_YAW = 0.130, -0.040, 1.6755
CAP = 0.30


def load(path):
    """read deg,r or deg,r1..rK; several columns are median-filtered"""
    deg, rows = [], []
    with open(path, encoding='utf-8') as fh:
        for line in fh:
            p = line.strip().split(',')
            if len(p) < 2 or p[0] == 'deg':
                continue
            try:
                d = float(p[0])
                vals = [float(v) for v in p[1:] if v != '']
            except ValueError:
                continue
            if not vals:
                continue
            r = float(np.median(vals))
            if 0.25 <= r <= 3.60:
                deg.append(d)
                rows.append(r)
    return np.radians(np.array(deg)), np.array(rows)


def to_base(ang, r):
    """sensor ray -> chassis frame, mirroring the finished body point"""
    px = r * np.cos(ang)
    py = r * np.sin(ang)
    c, s = math.cos(MOUNT_YAW), math.sin(MOUNT_YAW)
    bx = c * px - s * py + MOUNT_X
    by = s * px + c * py + MOUNT_Y
    return bx, -by


def best_pose(bx, by, walls, yaws, xs, ys):
    X, Y = np.meshgrid(xs, ys)
    best = (9.99, 0.0, 0.0, 0.0)
    for yaw in yaws:
        c, s = math.cos(yaw), math.sin(yaw)
        p0 = c * bx - s * by
        p1 = s * bx + c * by
        dist = None
        for nx, ny, d in walls:
            shift = nx * X + ny * Y
            e = np.abs(nx * p0[None, None, :] + ny * p1[None, None, :] + shift[:, :, None] - d)
            e = np.minimum(e, CAP)
            dist = e if dist is None else np.minimum(dist, e)
        cost = dist.mean(axis=2)
        i, j = np.unravel_index(np.argmin(cost), cost.shape)
        if cost[i, j] < best[0]:
            best = (float(cost[i, j]), float(X[i, j]), float(Y[i, j]), math.degrees(yaw))
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv')
    ap.add_argument('--x0', type=float, default=0.0)
    ap.add_argument('--y0', type=float, default=0.0)
    ap.add_argument('--w', type=float, default=3.02)
    ap.add_argument('--h', type=float, default=2.00)
    ap.add_argument('--step', type=float, default=0.04)
    ap.add_argument('--top', type=int, default=6)
    args = ap.parse_args()

    ang, r = load(args.csv)
    bx, by = to_base(ang, r)
    keep = np.hypot(bx, by) < 4.0
    bx, by = bx[keep], by[keep]
    if len(bx) > 120:
        idx = np.linspace(0, len(bx) - 1, 120).astype(int)
        bx, by = bx[idx], by[idx]
    print('points %d' % len(bx))

    x0, y0, w, h = args.x0, args.y0, args.w, args.h
    walls = [(-1.0, 0.0, -x0), (1.0, 0.0, x0 + w),
             (0.0, -1.0, -y0), (0.0, 1.0, y0 + h)]
    xs = np.arange(x0 + 0.14, x0 + w - 0.13, args.step)
    ys = np.arange(y0 + 0.14, y0 + h - 0.13, args.step)

    coarse = best_pose(bx, by, walls, np.radians(np.arange(160.0, 201.0, 1.0)), xs, ys)
    print('coarse  cost %.4f m  at (%.2f, %.2f, %+.1f deg)' % coarse)
    fine_yaws = np.radians(np.arange(coarse[3] - 1.5, coarse[3] + 1.6, 0.25))
    fine_xs = np.arange(coarse[1] - 0.06, coarse[1] + 0.061, 0.01)
    fine_ys = np.arange(coarse[2] - 0.06, coarse[2] + 0.061, 0.01)
    fine = best_pose(bx, by, walls, fine_yaws, fine_xs, fine_ys)
    print('fine    cost %.4f m  at (%.3f, %.3f, %+.2f deg)' % fine)

    # what the walls themselves say: distance from the chassis to each wall,
    # measured in the chassis frame at the solved heading
    c, s = math.cos(math.radians(fine[3])), math.sin(math.radians(fine[3]))
    p0 = c * bx - s * by
    p1 = s * bx + c * by
    print('gaps to the model walls: '
          'south %+.3f  north %+.3f  west %+.3f  east %+.3f  (0 = on the model line)'
          % (fine[2] - y0, (y0 + h) - fine[2], fine[1] - x0, (x0 + w) - fine[1]))


if __name__ == '__main__':
    main()
