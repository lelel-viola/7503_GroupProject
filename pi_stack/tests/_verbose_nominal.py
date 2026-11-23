import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim_harness as H

PARAMS = os.path.join(H.GM_SRC, 'config', 'game_params.yaml')
TRUE = {'A': (1.119, 0.519), 'B': (1.817, 1.366),
        'C': (1.314, 1.695), 'D': (1.922, 0.368)}

p = H.load_params(PARAMS)
loader = lambda: H.load_node_module(None, H.GM_SRC)
w, gm = H.run_game(loader, p, TRUE, seed=1, verbose=True)
print('---')
print('time %.1f  collisions %s  carried_hits %s  slots %s' %
      (w.t, w.collisions, sorted(w.carried_hits), sorted(gm._slots_used)))
