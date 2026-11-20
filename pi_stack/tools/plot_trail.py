"""Annotated mission trail: field, racks, slots, phases, numbered stops."""
import csv, math, re, sys
from PIL import Image, ImageDraw, ImageFont

POSE = sys.argv[1] if len(sys.argv) > 1 else 'pose.csv'
LOG  = sys.argv[2] if len(sys.argv) > 2 else 'game_manager.log'
OUT  = sys.argv[3] if len(sys.argv) > 3 else 'trail.png'

FIELD_W, FIELD_H = 3.02, 2.00
RACKS = {'A': (1.334, 0.321, 0.0), 'B': (1.935, 1.610, 0.0),
         'C': (1.135, 1.460, 0.0), 'D': (1.835, 0.621, 0.0)}
SLOTS = [(0.20, 0.52), (0.20, 1.48), (0.55, 0.52), (0.55, 1.48)]
RDX, RDY = 0.14, 0.35

W, H, M = 1120, 760, 60
sx = (W - 2 * M) / FIELD_W
sy = (H - 2 * M) / FIELD_H
S = min(sx, sy)


def X(x):
    return M + x * S


def Y(y):
    return H - M - y * S


img = Image.new('RGB', (W, H), (247, 247, 244))
d = ImageDraw.Draw(img)
try:
    f14 = ImageFont.truetype('arial.ttf', 14)
    f18 = ImageFont.truetype('arialbd.ttf', 18)
    f24 = ImageFont.truetype('arialbd.ttf', 24)
except Exception:
    f14 = f18 = f24 = ImageFont.load_default()

# field + zones
d.rectangle([X(0), Y(FIELD_H), X(FIELD_W), Y(0)], outline=(90, 70, 40), width=4)
d.rectangle([X(0), Y(1.70), X(0.80), Y(0.30)], outline=(120, 170, 110), width=2)
d.text((X(0.06), Y(1.66)), 'DESTINATION', font=f14, fill=(110, 160, 100))
d.rectangle([X(2.42), Y(1.40), X(3.02), Y(0.60)], outline=(110, 150, 200), width=2)
d.text((X(2.50), Y(1.36)), 'START', font=f14, fill=(90, 140, 190))

for k, (cx, cy, yaw) in RACKS.items():
    d.rectangle([X(cx - RDX / 2), Y(cy + RDY / 2), X(cx + RDX / 2), Y(cy - RDY / 2)],
                outline=(205, 150, 40), width=3)
    d.text((X(cx) - 6, Y(cy) - 9), k, font=f18, fill=(170, 110, 20))

for i, (sx_, sy_) in enumerate(SLOTS, 1):
    d.line([X(sx_ - 0.05), Y(sy_ - 0.05), X(sx_ + 0.05), Y(sy_ + 0.05)], fill=(150, 150, 150), width=2)
    d.line([X(sx_ - 0.05), Y(sy_ + 0.05), X(sx_ + 0.05), Y(sy_ - 0.05)], fill=(150, 150, 150), width=2)
    d.text((X(sx_) + 8, Y(sy_) - 18), str(i), font=f14, fill=(120, 120, 120))

# phase windows from the game-manager log
t0 = None
events = []
for line in open(LOG, errors='ignore'):
    m = re.search(r'\[(\d+\.\d+)\]', line)
    if not m or 'game_manager]: ' not in line:
        continue
    t = float(m.group(1))
    msg = line.split('game_manager]: ', 1)[1].strip()
    if 'START scanned' in msg and t0 is None:
        t0 = t
    if 'state -> ' in msg:
        events.append((t, 'STATE', msg.split('state -> ')[1].split()[0]))
    if 'rack QR confirmed' in msg:
        events.append((t, 'RACK', re.search(r'RACK(\w)_', msg).group(1)))
    if 'shipment delivered' in msg:
        events.append((t, 'DROP', msg))

pts = []
for row in csv.DictReader(open(POSE)):
    pts.append((float(row['t']), float(row['x']), float(row['y']), float(row['yaw'])))
pts = [p for p in pts if t0 is None or p[0] >= t0]

COL = {'DRIVE_TO_RACK': (60, 110, 200), 'DOCK_RACK': (230, 150, 40),
       'LIFT_UP': (200, 90, 200), 'DRIVE_TO_DEST': (50, 160, 80),
       'DOCK_SLOT': (220, 70, 70), 'LIFT_DOWN': (150, 90, 200),
       'EXIT_SLOT': (120, 120, 120), 'SPIN_END': (90, 90, 200),
       'DRIVE_TO_REAR_PAD': (150, 120, 60), 'WAIT_END_QR': (90, 90, 200)}


def phase_at(t):
    cur = 'WAIT_START'
    for et, kind, val in events:
        if kind == 'STATE' and et <= t:
            cur = val
    return cur


prev = None
last_arrow = 0.0
length = 0.0
for (t, x, y, yaw) in pts:
    if prev:
        length += math.hypot(x - prev[1], y - prev[2])
    # a jump means a teleport (should not happen on the bench)
    if prev and math.hypot(x - prev[1], y - prev[2]) > 0.5:
        d.line([X(prev[1]), Y(prev[2]), X(x), Y(y)], fill=(255, 0, 0), width=3)
    elif prev:
        c = COL.get(phase_at(t), (120, 120, 120))
        d.line([X(prev[1]), Y(prev[2]), X(x), Y(y)], fill=c, width=3)
        if t - last_arrow > 2.5:
            d.ellipse([X(x) - 3, Y(y) - 3, X(x) + 3, Y(y) + 3], fill=c)
            last_arrow = t
    prev = (t, x, y, yaw)

n = 0
for t, kind, val in events:
    if kind == 'RACK':
        n += 1
        p = [q for q in pts if q[0] >= t]
        if p:
            cx, cy = p[0][1], p[0][2]
            d.ellipse([X(cx) - 15, Y(cy) - 15, X(cx) + 15, Y(cy) + 15],
                      fill=(255, 255, 255), outline=(0, 0, 0), width=3)
            d.text((X(cx) - 7, Y(cy) - 11), val, font=f18, fill=(0, 0, 0))

if pts:
    x, y, yaw = pts[-1][1], pts[-1][2], pts[-1][3]
    d.polygon([(X(x) + 16 * math.cos(yaw), Y(y) - 16 * math.sin(yaw)),
               (X(x) + 10 * math.cos(yaw + 2.5), Y(y) - 10 * math.sin(yaw + 2.5)),
               (X(x) + 10 * math.cos(yaw - 2.5), Y(y) - 10 * math.sin(yaw - 2.5))],
              fill=(0, 0, 0))


leg = [('drive to rack', (60, 110, 200)), ('dock (servo)', (230, 150, 40)),
       ('carry to slot', (50, 160, 80)), ('drop (servo)', (220, 70, 70)),
       ('other / turning', (120, 120, 120))]
x0 = M
for name, c in leg:
    d.line([x0, H - 28, x0 + 26, H - 28], fill=c, width=5)
    d.text((x0 + 32, H - 36), name, font=f14, fill=(60, 60, 60))
    x0 += 32 + d.textlength(name, font=f14) + 24

d.text((M, 20), 'mission trail  —  discs = rack pick-up (letter), X = drop slot',
       font=f18, fill=(40, 40, 40))
d.text((M + 640, 22), 'path length %.1f m' % length, font=f18, fill=(40, 40, 40))
img.save(OUT)
print('wrote', OUT, 'samples', len(pts), 'length %.2f m' % length)
