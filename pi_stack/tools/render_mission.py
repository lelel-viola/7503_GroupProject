#!/usr/bin/env python3
"""Render a mission (real game_manager, fake world) to an MP4 you can show in the report.

    cd pi_stack
    python3 tools/render_mission.py --scenario nominal  --out /tmp/nominal.mp4
    python3 tools/render_mission.py --scenario lift-fault --out /tmp/lift.mp4
    python3 tools/render_mission.py --scenario nav-refusals --out /tmp/nav.mp4

Scenarios are the ones in tests/test_mission_mc.py; the video is a real replay of the
real node - the world, the QR camera and Nav2 are the fakes.

Needs ffmpeg on PATH and Pillow.  Frames are drawn in a 1287x760 RGBA canvas and piped
straight into ffmpeg, so nothing is written to disk except the MP4.
"""
import argparse
import math
import os
import shutil
import subprocess
import sys

from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
PI_STACK = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(PI_STACK, 'tests'))
import sim_harness as H  # noqa: E402

PARAMS = os.path.join(H.GM_SRC, 'config', 'game_params.yaml')
TRUE = {'A': (1.119, 0.519), 'B': (1.817, 1.366),
                'C': (1.314, 1.695), 'D': (1.922, 0.368)}

SCENARIOS = {
    'nominal': dict(seed=1),
    # The calibrated jig pose: the same numbers `start_match.sh --calibrated` uses
    # on the field, so this video is what the run should look like out there.
    'jig': dict(seed=1, params=dict(start_x=2.8955, start_y=1.0500, start_yaw=3.1416)),
    'nav-refusals': dict(seed=1, nav_fail_n=3),
    'lift-fault': dict(seed=1, lift_dead=True),
    'slow-0.7x': dict(seed=1, speed_scale=0.7),
    # C's front plate is unreadable: the robot has to drive round the back and spin there
    'rear-dock': dict(seed=8, blind={('C', 'front')},
                      params=dict(rack_scan_timeout=6.0, rack_qr_cache_time=0.0)),
    # 字母序就是默认（FIX_NOTES §19），保留这个名字方便旧命令继续能用
    'alphabetical': dict(seed=1, params=dict(rack_order='A,B,C,D')),
    # 仅作对照：字母序是课程强制，这个场景跑出来好看但不合规，别拿去比赛演示
    'dcab': dict(seed=1, params=dict(rack_order='D,C,A,B')),
    # 同上但顺序改成 D->A->C->B（A 最近、C 在北、B 在东北）
    'dfront-rear-acb': dict(seed=1, params=dict(
        rack_order='D,A,C,B',
        rack_d_prefer_back=False,
        rack_a_prefer_back=True,
        rack_c_prefer_back=True,
        rack_b_prefer_back=True)),
    # D 走正面，举完转到背面站位，C/A/B 全部从背面取：全程只旋转一次
    'dfront-rear-rest': dict(seed=1, params=dict(
        rack_d_prefer_back=False,
        rack_c_prefer_back=True,
        rack_a_prefer_back=True,
        rack_b_prefer_back=True)),
}

# --------------------------------------------------------------------------- layout
SCALE = 330.0                  # px per metre
X0, Y0 = 26, 64                # field origin (bottom-left corner) on the canvas
POST = 0.12                    # START / END marker: 12 x 12 cm square post
QR = 0.06                      # the organisers' plate on its face
PANEL_X = X0 + int(3.02 * SCALE) + 16
W = PANEL_X + 246
H_CANVAS = Y0 + int(2.00 * SCALE) + 44

INK = (38, 46, 60)
DIM = (110, 120, 134)
WALL = (108, 74, 48)
FLOOR = (238, 236, 230)
DEST = (176, 216, 168)
START = (170, 200, 232)
RACK = (240, 190, 70)
RACK_HELD = (232, 132, 60)
ROBOT = (255, 255, 255)
TRAIL = (72, 104, 196)

FONT_CANDIDATES = [
    'C:/Windows/Fonts/segoeui.ttf',
    'C:/Windows/Fonts/arial.ttf',
    '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',
    '/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf',
]


def font(size, bold=False):
    paths = []
    for p in FONT_CANDIDATES:
        if bold:
            paths.append(p.replace('segoeui', 'segoeuib').replace('arial', 'arialbd')
                         .replace('DejaVuSans', 'DejaVuSans-Bold')
                         .replace('LiberationSans-Regular', 'LiberationSans-Bold'))
        paths.append(p)
    for p in paths:
        if os.path.exists(p):
            try:
                return ImageFont.truetype(p, size)
            except OSError:
                continue
    return ImageFont.load_default()


def sx(x):
    return X0 + x * SCALE


def sy(y):
    return Y0 + (2.00 - y) * SCALE


def rect_world(draw, x, y, w, h, **kw):
    draw.rectangle([sx(x), sy(y + h), sx(x + w), sy(y)], **kw)


# --------------------------------------------------------------------------- capture
def capture(scenario):
    kwargs = dict(SCENARIOS[scenario])
    over = kwargs.pop('params', {})
    params = H.load_params(PARAMS)
    params.update(over)
    snaps = []
    orig = H.World.step
    period = [0.12]
    last = [-1e9]

    def step(self, dt):
        orig(self, dt)
        if self.t - last[0] >= period[0]:
            last[0] = self.t
            snaps.append(dict(
                t=self.t,
                robot=(self.robot.x, self.robot.y, self.robot.yaw),
                racks={k: (v['x'], v['y'], v['yaw']) for k, v in self.racks.items()},
                held=self.attached if self.lifted else None,
                state=getattr(self.gm, '_state', None),
                score=5 * len(self.racks_in_zone()),
                delivered=len(self.racks_in_zone()),
                delivered_letters=sorted(self.racks_in_zone()),
                collisions=dict(self.collisions),
                goal=(self.pending_nav['goal'] if self.pending_nav else None),
                reason=self.done_reason,
                blind=set(kwargs.get('blind') or ()),
                log=list(self.logs[-9:]),
            ))

    H.World.step = step
    try:
        world, gm = H.run_game(lambda: H.load_node_module(None, H.GM_SRC), params, TRUE,
                               **kwargs)
    finally:
        H.World.step = orig
    return snaps, world


# --------------------------------------------------------------------------- drawing
def draw_frame(snap, scenario, total):
    img = Image.new('RGBA', (W, H_CANVAS), (250, 250, 248, 255))
    d = ImageDraw.Draw(img, 'RGBA')
    f_small, f_body, f_big = font(13), font(15), font(30, bold=True)
    f_state = font(17, bold=True)

    # ---- field
    rect_world(d, 0, 0, 3.02, 2.00, fill=FLOOR, outline=None)
    rect_world(d, 0.0, 0.3, 0.8, 1.4, fill=DEST + (170,), outline=(120, 170, 120, 255))
    d.text((sx(0.12), sy(1.0)), 'DESTINATION', font=f_small, fill=(70, 110, 70, 255))
    rect_world(d, 2.42, 0.6, 0.6, 0.8, fill=START + (170,), outline=(110, 145, 190, 255))
    d.text((sx(2.47), sy(1.12)), 'START', font=f_small, fill=(60, 90, 140, 255))
    d.line([sx(0), sy(0), sx(3.02), sy(0), sx(3.02), sy(2.0), sx(0), sy(2.0), sx(0), sy(0)],
           fill=WALL, width=7, joint='curve')

    # ---- START and END markers: a 12 x 12 cm square post tucked into a corner of
    #      its zone (START: bottom-left of the blue START area, END: bottom-right of
    #      the destination area).  The plate sits on the 45-degree face: normal is
    #      (+0.707, +0.707), so the robot reads it from the south-west.
    cn, sn = math.cos(H.PLATE_NYAW), math.sin(H.PLATE_NYAW)
    for label, (px, py), up in (('START QR', H.START_PLATE, 1), ('END QR', H.END_PLATE, 1)):
        rect_world(d, px - POST / 2.0, py - POST / 2.0, POST, POST,
                   fill=(74, 82, 96, 255), outline=(36, 42, 54, 255))
        cx, cy = px + (POST / 2.0 - 0.006) * cn, py + (POST / 2.0 - 0.006) * sn
        tx, ty = -sn, cn                      # tangent: plate length runs along it
        hl, ht = QR / 2.0, 0.006              # half length, half thickness
        d.polygon([(sx(cx + hl * tx + ht * cn), sy(cy + hl * ty + ht * sn)),
                   (sx(cx - hl * tx + ht * cn), sy(cy - hl * ty + ht * sn)),
                   (sx(cx - hl * tx - ht * cn), sy(cy - hl * ty - ht * sn)),
                   (sx(cx + hl * tx - ht * cn), sy(cy + hl * ty - ht * sn))],
                  fill=(250, 250, 248, 255), outline=(30, 30, 30, 255))
        d.text((sx(px) + 12, sy(py) + up * 10), label, font=f_small, fill=(70, 70, 70, 255))

    # ---- camera cone (drawn under the racks so the field stays readable)
    rx, ry, ryaw = snap['robot']
    cone = [(sx(rx), sy(ry))]
    for a in (ryaw - 0.5, ryaw + 0.5):
        cone.append((sx(rx + 1.05 * math.cos(a)), sy(ry + 1.05 * math.sin(a))))
    d.polygon(cone, fill=(255, 226, 120, 46))

    # ---- racks (portal frames, one QR plate per face)
    done = set(snap.get('delivered_letters') or [])
    for k, (rx, ry, ryaw) in snap['racks'].items():
        held = snap['held'] == k
        col = RACK_HELD if held else ((96, 158, 96) if k in done else RACK)
        hw, hh = 0.07 * SCALE, 0.175 * SCALE
        cx, cy = sx(rx), sy(ry)
        d.rectangle([cx - hw, cy - hh, cx + hw, cy + hh], outline=col, width=3)
        for ex in (-hw, hw):                      # legs
            for ey in (-hh, hh):
                d.ellipse([cx + ex - 4, cy + ey - 4, cx + ex + 4, cy + ey + 4], fill=col)
        d.line([cx - hw, cy, cx + hw, cy], fill=col, width=3)   # top rails
        # Both faces of a rack carry the same plate (see FIX_NOTES §12): the
        # front one on the +x face, the back one on the -x face.
        blind = snap.get('blind') or set()
        for face, ex in (('front', cx + hw), ('back', cx - hw)):
            if face == 'front':
                box = [ex - 5, cy - 11, ex + 2, cy + 11]
            else:
                box = [ex - 2, cy - 11, ex + 5, cy + 11]
            if (k, face) in blind:
                d.rectangle(box, fill=(250, 250, 248, 255),
                            outline=(190, 60, 50, 255), width=1)
                d.line([box[0], cy + 11, box[2], cy - 11], fill=(190, 60, 50, 255), width=1)
            else:
                d.rectangle(box,
                            fill=(30, 30, 30, 255) if not held else (90, 40, 10, 255))
        d.text((cx, cy + 6), k, font=font(20, bold=True),
               fill=(40, 88, 40, 255) if k in done else (90, 60, 10, 255), anchor='mm')
        if k in done:
            d.text((cx, cy + hh + 10), 'dropped', font=font(11), fill=(60, 110, 60, 255),
                   anchor='mm')
        if held:
            d.text((cx, cy - 26), 'LIFTED', font=f_small, fill=(180, 70, 20, 255), anchor='mm')

    # ---- Nav2 goal still in flight
    goal = snap.get('goal')
    if goal:
        gx, gy = sx(goal[0]), sy(goal[1])
        d.ellipse([gx - 7, gy - 7, gx + 7, gy + 7], outline=(72, 104, 196, 210), width=2)
        d.line([gx - 11, gy, gx + 11, gy], fill=(72, 104, 196, 210), width=1)
        d.line([gx, gy - 11, gx, gy + 11], fill=(72, 104, 196, 210), width=1)
        d.line([(sx(rx), sy(ry)), (gx, gy)], fill=(72, 104, 196, 60), width=2)

    # ---- trail
    trail = snap.get('trail')
    if trail and len(trail) > 1:
        d.line([(sx(x), sy(y)) for x, y in trail], fill=TRAIL + (140,), width=2)

    # ---- robot
    rx, ry, ryaw = snap['robot']
    c, s_ = math.cos(ryaw), math.sin(ryaw)
    hx, hy = 0.1145, 0.097
    corners = []
    for dx, dy in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy)):
        corners.append((sx(rx + dx * c - dy * s_), sy(ry + dx * s_ + dy * c)))
    d.polygon(corners, fill=ROBOT, outline=INK)
    d.line([(sx(rx), sy(ry)), (sx(rx + 0.30 * c), sy(ry + 0.30 * s_))], fill=INK, width=3)
    if snap['held']:
        d.ellipse([sx(rx) - 5, sy(ry) - 5, sx(rx) + 5, sy(ry) + 5],
                  fill=(232, 132, 60, 255))

    # ---- right panel
    d.text((PANEL_X, 18), 'DASE7503  mission replay', font=font(16, bold=True), fill=INK)
    d.text((PANEL_X, 40), f'{scenario}', font=f_small, fill=DIM)
    d.line([PANEL_X, 62, W - 12, 62], fill=(214, 214, 210), width=1)

    t = snap['t']
    d.text((PANEL_X, 74), f'{t:6.1f} s', font=f_big, fill=INK)
    d.text((PANEL_X + 130, 92), '/ 180 s', font=f_body, fill=DIM)
    d.rectangle([PANEL_X, 118, W - 12, 128], fill=(226, 226, 222))
    frac = min(1.0, t / 180.0)
    bar = (72, 104, 196) if frac < 0.83 else (208, 92, 60)
    d.rectangle([PANEL_X, 118, PANEL_X + frac * (W - 12 - PANEL_X), 128], fill=bar)

    d.text((PANEL_X, 142), 'state', font=f_small, fill=DIM)
    d.text((PANEL_X, 158), str(snap['state']), font=f_state, fill=INK)
    d.text((PANEL_X, 190), 'score', font=f_small, fill=DIM)
    d.text((PANEL_X, 206), f"{snap['score']}   ({snap['delivered']}/4 racks)",
           font=f_state, fill=INK)
    d.text((PANEL_X, 238), 'collisions', font=f_small, fill=DIM)
    col = (176, 42, 42) if sum(snap['collisions'].values()) else INK
    d.text((PANEL_X, 254), f"wall {snap['collisions']['wall']}   "
                           f"rack {snap['collisions']['rack']}", font=f_body, fill=col)

    if snap['held']:
        d.text((PANEL_X, 284), f"carrying rack {snap['held']}", font=f_body,
               fill=(180, 90, 30))
    d.line([PANEL_X, 306, W - 12, 306], fill=(214, 214, 210), width=1)
    d.text((PANEL_X, 314), 'log', font=f_small, fill=DIM)
    y = 332
    for (lt, level, msg) in snap['log']:
        colour = {'WARN': (168, 108, 20), 'ERROR': (176, 42, 42)}.get(level, (74, 80, 92))
        head = f'{lt:6.1f} '
        d.text((PANEL_X, y), head, font=font(11), fill=(160, 160, 158))
        words, line = msg.split(), ''
        for w_ in words:
            probe = (line + ' ' + w_).strip()
            if d.textlength(probe, font=font(11)) > W - PANEL_X - 52:
                d.text((PANEL_X + 42, y), line, font=font(11), fill=colour)
                y += 13
                line = w_
            else:
                line = probe
        d.text((PANEL_X + 42, y), line, font=font(11), fill=colour)
        y += 14
        if y > H_CANVAS - 20:
            break

    if snap['reason']:
        d.text((PANEL_X, H_CANVAS - 40), 'finished:', font=f_small, fill=DIM)
        d.text((PANEL_X, H_CANVAS - 24), snap['reason'][:34], font=f_body,
               fill=(176, 42, 42))

    # ---- footer on the field
    d.text((X0 + 4, H_CANVAS - 32),
           'black bar on a rack face = that face has a QR plate (both do); '
           'red slash = made unreadable on purpose',
           font=font(11), fill=(150, 150, 148))
    d.text((X0 + 4, H_CANVAS - 14),
           f'real game_manager_node.py, fake ROS/Nav2/camera  ·  seed {SCENARIOS[scenario].get("seed", 1)}'
           f'  ·  {total:.1f} s of mission in {total / 3.0:.0f} s of video (3x)',
           font=font(11), fill=(150, 150, 148))
    return img.convert('RGB')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scenario', default='nominal', choices=sorted(SCENARIOS))
    ap.add_argument('--out', required=True)
    ap.add_argument('--fps', type=int, default=25)
    ap.add_argument('--crf', type=int, default=23)
    ap.add_argument('--allow-noncompliant', action='store_true',
                    help='render a scenario that does NOT use the mandatory '
                         'alphabetical order (comparison only, never for the submission)')
    args = ap.parse_args()

    if shutil.which('ffmpeg') is None:
        sys.exit('ffmpeg not on PATH')

    # The course requires A-B-C-D.  Two scenarios exist only to show what the
    # cheaper orders would look like, so they refuse to render by default.
    order = (SCENARIOS[args.scenario].get('params') or {}).get('rack_order')
    if order and [t.strip() for t in str(order).split(',')] != ['A', 'B', 'C', 'D'] \
            and not args.allow_noncompliant:
        sys.exit(f'{args.scenario} uses rack_order={order}, which breaks the '
                 f'mandatory alphabetical order. Pass --allow-noncompliant if you '
                 f'only want a comparison clip. See FIX_NOTES 19.5.')

    snaps, world = capture(args.scenario)
    # keep the trail: rebuild it as we go (cheap, avoids storing it per snapshot)
    total = snaps[-1]['t'] if snaps else 0.0
    print(f'{args.scenario}: {len(snaps)} frames, {total:.1f} s, '
          f"{world.done_reason or 'no result'}, {len(world.racks_in_zone())} racks")

    cmd = ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
           '-s', f'{W}x{H_CANVAS}', '-r', str(args.fps), '-i', '-',
           '-an', '-vcodec', 'libx264', '-pix_fmt', 'yuv420p', '-crf', str(args.crf),
           '-movflags', '+faststart', args.out]
    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)

    trail = []
    for i, snap in enumerate(snaps):
        x, y = snap['robot'][0], snap['robot'][1]
        if not trail or math.hypot(x - trail[-1][0], y - trail[-1][1]) > 0.02:
            trail.append((x, y))
        snap['trail'] = trail
        proc.stdin.write(draw_frame(snap, args.scenario, total).tobytes())
        if i % 200 == 0:
            print(f'  frame {i}/{len(snaps)}', end='\r')
    proc.stdin.close()
    rc = proc.wait()
    print(f'  wrote {args.out} ({os.path.getsize(args.out) / 1e6:.1f} MB, rc={rc})')
    return rc


if __name__ == '__main__':
    sys.exit(main())
