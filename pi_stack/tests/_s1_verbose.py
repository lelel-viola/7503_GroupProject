"""Scenario 1 exactly as tests/test_game_manager_sim.py runs it, with verbose output,
so the first collision can be located in time.

    cd pi_stack && python tests/_s1_verbose.py
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sim_harness as H  # noqa: E402
from test_game_manager_sim import PARAMS, LOADER, TRUE, with_params  # noqa: E402

world, gm = H.run_game(LOADER, with_params(), TRUE, seed=1, verbose=True)
print('\n--- result')
print('delivered :', gm._delivered, gm._slots_used)
print('in zone   :', sorted(world.racks_in_zone()))
print('time      : %.1f s' % world.t)
print('collisions:', world.collisions)
print('state     :', gm._state)
