"""One nominal scenario, verbose, so every contact prints with its timestamp and pose."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
STACK = os.path.dirname(HERE)
sys.path.insert(0, HERE)

import sim_harness as H  # noqa: E402

PARAMS = os.path.join(H.SRC if hasattr(H, 'SRC') else H.GM_SRC, 'config', 'game_params.yaml')
TRUE = 0  # placeholder, replaced below

import importlib.util as _u  # noqa: E402

spec = _u.spec_from_file_location('tgs', os.path.join(HERE, 'test_game_manager_sim.py'))
mod = _u.module_from_spec(spec)
spec.loader.exec_module(mod)
TRUE = mod.TRUE

p = H.load_params(PARAMS)
loader = lambda: H.load_node_module(None, H.GM_SRC)  # noqa: E731
world, gm = H.run_game(loader, p, TRUE, seed=1, verbose=True)
print('\ndelivered   :', gm._delivered, 'slots', gm._slots_used)
print('reason      :', getattr(gm, '_finish_reason', None) or gm._state)
print('time        : %.1f s' % world.t)
print('collisions  :', world.collisions)
print('spins/turns :', world.spins, world.turns, 'sweeps', world.spin_sweeps)
