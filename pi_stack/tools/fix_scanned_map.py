#!/usr/bin/env python3
"""Re-align a slam-built map with the game-field axes.

slam_toolbox decides the map frame from its first scan match, so the saved pgm
comes out rotated by a degree or two (and offset) relative to the odom frame the
field coordinates live in.  Nav2 goals come from `game_params.yaml`, so the map
has to be axis-aligned with the field or every goal is off by that rotation.

Give this script the `map -> odom` transform slam was using when the map was
saved; it resamples the image into odom (= field) coordinates and writes a new
pgm + yaml whose origin is a clean multiple of the resolution.

    fix_scanned_map.py field_scanned.pgm --map-to-odom 0.03 -0.02 0.21 \
        --origin -0.35 -0.35 --out field.pgm
"""

import argparse
import math
import sys

import numpy as np


def read_pgm(path):
    with open(path, 'rb') as handle:
        raw = handle.read()
    fields = []
    pos = 0
    while len(fields) < 4:
        while raw[pos:pos + 1].isspace():
            pos += 1
        if raw[pos:pos + 1] == b'#':
            while raw[pos:pos + 1] != b'\n':
                pos += 1
            continue
        start = pos
        while not raw[pos:pos + 1].isspace():
            pos += 1
        fields.append(raw[start:pos])
    pos += 1
    magic, width, height, maxval = fields[0], int(fields[1]), int(fields[2]), int(fields[3])
    if magic != b'P5' or maxval > 255:
        raise SystemExit(f'only 8-bit binary PGM (P5) is supported, got {magic!r}')
    data = np.frombuffer(raw[pos:pos + width * height], dtype=np.uint8)
    return data.reshape(height, width)


def read_yaml(path):
    meta = {}
    with open(path, 'r', encoding='utf-8') as handle:
        for line in handle:
            if ':' not in line:
                continue
            key, value = line.split(':', 1)
            meta[key.strip()] = value.strip()
    origin = meta.get('origin', '[0, 0, 0]').strip('[]').split(',')
    meta['origin'] = [float(v) for v in origin]
    meta['resolution'] = float(meta.get('resolution', 0.05))
    return meta


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('pgm')
    parser.add_argument('--map-to-odom', nargs=3, type=float, required=True,
                        metavar=('X', 'Y', 'YAW'))
    parser.add_argument('--origin', nargs=2, type=float, default=(-0.35, -0.35),
                        metavar=('X', 'Y'))
    parser.add_argument('--out', required=True)
    args = parser.parse_args()

    src = read_pgm(args.pgm)
    meta = read_yaml(args.pgm.rsplit('.', 1)[0] + '.yaml')
    res = meta['resolution']
    ox, oy, _ = meta['origin']

    mx, my, myaw = args.map_to_odom
    height, width = src.shape

    # Output grid, in odom (== field) coordinates.
    out_ox, out_oy = args.origin
    out_w = int(math.ceil((3.02 + 2 * abs(out_ox)) / res))
    out_h = int(math.ceil((2.00 + 2 * abs(out_oy)) / res))
    out = np.full((out_h, out_w), 205, dtype=np.uint8)   # unknown

    c, s = math.cos(myaw), math.sin(myaw)
    for j in range(out_h):
        oy_world = out_oy + (out_h - 1 - j + 0.5) * res
        for i in range(out_w):
            ox_world = out_ox + (i + 0.5) * res
            # odom -> map (inverse of map->odom)
            dx, dy = ox_world - mx, oy_world - my
            map_x = c * dx + s * dy
            map_y = -s * dx + c * dy
            si = int((map_x - ox) / res)
            sj = int((map_y - oy) / res)
            sj = height - 1 - sj
            if 0 <= si < width and 0 <= sj < height:
                out[j, i] = src[sj, si]

    # Everything beyond the four walls is "outside the field": mark it occupied
    # instead of unknown.  Nav2 runs with track_unknown_space: false, so unknown
    # cells read as free and the planner happily routes a path around the wall
    # through the lab.
    field_w, field_h = 3.02, 2.00
    for j in range(out_h):
        oy_world = out_oy + (out_h - 1 - j + 0.5) * res
        for i in range(out_w):
            ox_world = out_ox + (i + 0.5) * res
            if not (-0.02 <= ox_world <= field_w + 0.02 and
                    -0.02 <= oy_world <= field_h + 0.02):
                out[j, i] = 0

    out_path = args.out
    with open(out_path, 'wb') as handle:
        handle.write(f'P5\n{out_w} {out_h}\n255\n'.encode())
        handle.write(out.tobytes())
    with open(out_path.rsplit('.', 1)[0] + '.yaml', 'w', encoding='utf-8') as handle:
        handle.write(f'image: {out_path.rsplit("/", 1)[-1].rsplit(".", 1)[0]}.pgm\n')
        handle.write('mode: trinary\n')
        handle.write(f'resolution: {res}\n')
        handle.write(f'origin: [{out_ox}, {out_oy}, 0.0]\n')
        handle.write('negate: 0\n')
        handle.write('occupied_thresh: 0.65\n')
        handle.write('free_thresh: 0.196\n')

    occupied = int((out < 100).sum())
    print(f'wrote {out_path} ({out_w}x{out_h} @ {res} m, {occupied} occupied cells)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
