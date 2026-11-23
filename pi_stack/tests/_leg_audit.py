import os, sys, math
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim_harness as H

PARAMS = os.path.join(H.GM_SRC, 'config', 'game_params.yaml')
TRUE = {'A': (1.119, 0.519), 'B': (1.817, 1.366),
        'C': (1.314, 1.695), 'D': (1.922, 0.368)}

p = H.load_params(PARAMS)
loader = lambda: H.load_node_module(None, H.GM_SRC)

orig = H.World.plan_route
calls = []


def spy(self, x0, y0, x1, y1, *a, **kw):
    out = orig(self, x0, y0, x1, y1, *a, **kw)
    calls.append(((x0, y0), (x1, y1), list(out), dict(kw)))
    return out


H.World.plan_route = spy
w, gm = H.run_game(loader, p, TRUE, seed=1, verbose=False)
H.World.plan_route = orig

for i, (a, b, route, kw) in enumerate(calls[:6]):
    print('\nleg %d  (%.2f,%.2f) -> (%.2f,%.2f)  pad=%s pad_used=%s' %
          (i + 1, a[0], a[1], b[0], b[1], kw.get('pad'), kw.get('pad')))
    for (x, y) in route:
        print('     (%.3f, %.3f)' % (x, y))
    L = sum(math.hypot(route[k + 1][0] - route[k][0], route[k + 1][1] - route[k][1])
            for k in range(len(route) - 1))
    print('     length %.2f m  straight %.2f m' % (L, math.hypot(b[0] - a[0], b[1] - a[1])))
    racks = sorted(kw.get('racks') or [])
    print('     obstacles: %s' % (racks,))
