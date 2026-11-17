#!/usr/bin/env python3
"""Measure a CAD drop: bounding boxes + the numbers the robot code needs.

    python3 tools/measure_cad.py <dir-or-file> [--urdf path/to/robot.urdf]

Why this exists: the field numbers in `game_params.yaml` and the firmware constants
(`MOTOR_WHEEL_DIA`, `ROBOT_APB`, `camera_forward`, `camera_offset_y`, `plate_to_center`)
all come from the real robot.  Reading them off a photo is off by tens of millimetres —
this prints them from the CAD instead.

Formats
    .STL  binary or ASCII, exact bounding box (no CAD kernel needed)
    .STEP / .STP  bounding box from all CARTESIAN_POINTs (unit read from the header)
    .SLDPRT  not readable — export STEP from SolidWorks first

Notes
    * STEP files are often in metres (SolidWorks export) while STL is usually in mm;
      the unit is printed per file and mm is used for the summary.
    * A bbox is the *envelope*, not the shape: for "is the camera really at y=+0.06 m"
      that is exactly what you want; for "how much does the plate overhang" it is not.
"""
import argparse
import glob
import math
import os
import re
import struct
import sys

import numpy as np


# --------------------------------------------------------------------------- readers
def stl_points(path):
    """Vertices of a binary or ASCII STL, in file units (= usually mm)."""
    with open(path, 'rb') as fh:
        head = fh.read(84)
        if len(head) < 84:
            return None
        n_tri = struct.unpack('<I', head[80:84])[0]
        expect = 84 + 50 * n_tri
        size = os.path.getsize(path)
        if expect == size:
            fh.seek(84)
            raw = fh.read(50 * n_tri)
            arr = np.frombuffer(raw, dtype=np.uint8).reshape(n_tri, 50)
            tri = arr[:, 12:48].copy().view('<f4').reshape(n_tri, 3, 3)
            return tri.reshape(-1, 3).astype(float)
    # ASCII
    text = open(path, 'r', errors='ignore').read()
    vals = re.findall(r'vertex\s+([-\d.eE+]+)\s+([-\d.eE+]+)\s+([-\d.eE+]+)', text)
    if not vals:
        return None
    return np.array(vals, dtype=float)


def step_points(path):
    """CARTESIAN_POINT coordinates + the unit scale (to mm) declared in the file."""
    text = open(path, 'r', errors='ignore').read()
    pts = re.findall(r'CARTESIAN_POINT\s*\(\s*[^,]*,\s*\(([^)]*)\)', text)
    rows = []
    for p in pts:
        parts = [q.strip() for q in p.split(',')]
        if len(parts) < 3:
            continue
        try:
            rows.append([float(parts[0]), float(parts[1]), float(parts[2])])
        except ValueError:
            continue
    if not rows:
        return None, 1.0
    mm = 1.0
    if re.search(r'SI_UNIT\s*\(\s*\.MILLI\.\s*,\s*\.METRE\.', text):
        mm = 1.0
    elif re.search(r'SI_UNIT\s*\(\s*\*\s*,\s*\.METRE\.', text):
        mm = 1000.0
    elif re.search(r'CONVERSION_BASED_UNIT\s*\(\s*\'INCH\'', text, re.I):
        mm = 25.4
    return np.array(rows, dtype=float), mm


def load(path):
    ext = os.path.splitext(path)[1].lower()
    if ext == '.stl':
        pts = stl_points(path)
        if pts is None:
            return None
        # STL has no unit field: assume mm, but report the metres reading too.
        return pts, 1.0, 'assumed mm'
    if ext in ('.step', '.stp'):
        got = step_points(path)
        if got is None or got[0] is None:
            return None
        pts, mm = got
        return pts, mm, ('header: mm' if mm == 1.0 else 'header: m (x1000)')
    return None


# --------------------------------------------------------------------------- summary
INTERESTING = [
    ('wheel', r'(wheel|m_wheel|Link_wheel)'),
    ('base', r'(base_link|chassis|bottom|base)'),
    ('top plate', r'(plate|top|lift|new plate)'),
    ('camera', r'(camera|cam)'),
    ('servo', r'(servo|mg996|mg90)'),
    ('lidar', r'(lidar|ms200|laser)'),
]


def classify(name):
    low = name.lower()
    for label, pat in INTERESTING:
        if re.search(pat, low):
            return label
    return ''


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('path', help='directory or single CAD file')
    ap.add_argument('--urdf', help='also read a URDF and print wheel/joint offsets')
    args = ap.parse_args(argv)

    files = []
    if os.path.isdir(args.path):
        for ext in ('*.stl', '*.STL', '*.step', '*.stp', '*.STEP', '*.STP'):
            files += glob.glob(os.path.join(args.path, '**', ext), recursive=True)
    else:
        files = [args.path]
    files = sorted(set(files))
    if not files:
        print('no .stl/.step file found under %s' % args.path)
        print('(.SLDPRT cannot be read — export STEP from SolidWorks)')
        return 2

    print('%-42s %10s %10s %10s %10s  %s' %
          ('file', 'dx[mm]', 'dy[mm]', 'dz[mm]', 'unit', 'looks like'))
    print('-' * 104)
    rows = []
    for f in files:
        got = load(f)
        if got is None:
            print('%-42s %10s %10s %10s %10s  %s' % (os.path.basename(f), '-', '-', '-', '-',
                                                     'unreadable'))
            continue
        pts, mm, unit = got
        lo, hi = pts.min(axis=0) * mm, pts.max(axis=0) * mm
        d = hi - lo
        rows.append((os.path.basename(f), d, lo, hi, unit))
        print('%-42s %10.2f %10.2f %10.2f %10s  %s' %
              (os.path.basename(f), d[0], d[1], d[2], unit, classify(f)))

    if not rows:
        return 1

    # ---- envelope of everything (a robot is a stack of these parts)
    sane = [r for r in rows if max(r[1]) < 5000.0]
    for r in rows:
        if max(r[1]) >= 5000.0:
            print('  ! %s has a %.0f mm extent -> left out of the envelope '
                  '(stray point in the file, or the unit header is wrong)'
                  % (r[0], max(r[1])))
    if sane:
        lo = np.min([r[2] for r in sane], axis=0)
        hi = np.max([r[3] for r in sane], axis=0)
        env = hi - lo
        print('\nenvelope of %d/%d parts: %.1f x %.1f x %.1f mm'
              % (len(sane), len(rows), env[0], env[1], env[2]))
        if max(env) > 400:
            print('  (larger than a robot — is the field in this folder?)')
        print('rule limit is 300 x 300 x 180 mm; the tallest part usually sets the height')
        print('  (only meaningful if the parts sit in the ROBOT frame — an assembly export.\n'
         '   Loose part files are modelled around their own origin, so read the per-file\n'
         '   bbox instead and give me the assembly: plate z, camera xyz, lift plate xyz.)')

    # ---- the two constants that bite
    wheels = [r for r in rows if classify(r[0]) == 'wheel']
    if wheels:
        dia = max(max(r[1]) for r in wheels)      # the wheel's largest extent is its diameter
        circ = math.pi * dia
        print('\nwheel: dia %.2f mm -> MOTOR_WHEEL_CIRCLE %.1f   (motor.h)' % (dia, circ))
        print('       RoboMaster/Yahboom default is 48 mm / 150.8 — ours is 65 mm / 204.2')
    else:
        print('\nno part named like a wheel — the circumference constant cannot be derived here')

    if args.urdf:
        try:
            import xml.etree.ElementTree as ET
        except ImportError:
            return 0
        root = ET.parse(args.urdf).getroot()
        joints = {}
        for j in root.findall('joint'):
            o = j.find('origin')
            if o is None:
                continue
            xyz = [float(v) for v in o.get('xyz', '0 0 0').split()]
            joints[j.get('name')] = xyz
        wheels_xyz = [(n, v) for n, v in joints.items() if 'wheel' in n.lower()]
        if wheels_xyz:
            xs = sorted({round(abs(v[0]), 4) for _, v in wheels_xyz})
            ys = sorted({round(abs(v[1]), 4) for _, v in wheels_xyz})
            zs = sorted({round(abs(v[2]), 4) for _, v in wheels_xyz})
            print('\nURDF wheel joints: |x| %s  |y| %s  |z| %s (m)' % (xs, ys, zs))
            if len(xs) == 1 and len(ys) == 1:
                print('  ROBOT_APB = half-wheelbase + half-track = %.4f m  (car_motion.h)'
                      % (xs[0] + ys[0]))
                print('  旧值 0.115 会让 odom 转角虚报 %.2fx'
                      % ((xs[0] + ys[0]) / 0.115))

    print('\nnext: fill these into game_params.yaml / firmware, then run')
    print('  python3 pi_stack/tools/make_game_params.py && '
          'python3 pi_stack/tests/test_game_manager_sim.py   # expect 8/8')
    return 0


if __name__ == '__main__':
    sys.exit(main())
