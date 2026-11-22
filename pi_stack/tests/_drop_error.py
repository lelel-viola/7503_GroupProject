import os, sys, math
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim_harness as H

PARAMS = os.path.join(H.GM_SRC, 'config', 'game_params.yaml')
TRUE = {'A': (1.119, 1.481), 'B': (1.817, 0.634),
        'C': (1.314, 0.305), 'D': (1.922, 1.632)}

p = H.load_params(PARAMS)
loader = lambda: H.load_node_module(None, H.GM_SRC)
w, gm = H.run_game(loader, p, TRUE, seed=1, verbose=False)

pts = gm._destination_points
print('slot     rack   dx(mm) dy(mm)  dyaw(deg)  slot(x,y)')
worst = 0.0
for letter in gm._delivered:
    r = w.racks[letter]
    # which slot did it land in?  nearest nominal slot
    best = min(range(len(pts)), key=lambda i: math.hypot(pts[i][0]-r['x'], pts[i][1]-r['y']))
    sx, sy, syaw = pts[best]
    dx, dy = (r['x']-sx)*1000, (r['y']-sy)*1000
    dyaw = math.degrees(math.atan2(math.sin(r['yaw']-syaw), math.cos(r['yaw']-syaw)))
    worst = max(worst, math.hypot(dx, dy))
    print('%-8s %-6s %+6.0f %+6.0f  %+7.1f   (%.2f,%.2f)  slots used %s'
          % (best + 1, letter, dx, dy, dyaw, sx, sy, sorted(gm._slots_used)))
print('worst offset %.0f mm' % worst)
