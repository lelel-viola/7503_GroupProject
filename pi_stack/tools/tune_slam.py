#!/usr/bin/env python3
"""Tune slam_toolbox for this venue.

The room is full of chairs, table legs and the robot's own frame, the scan is
sparse, and the walls are close.  With the stock search window the matcher can
lock onto the wrong piece of furniture and jump, which is exactly what doubles
the walls on the saved map.  So: search less, do not loop close (the room is
one loop at most), integrate scans more often, ignore the frame.
"""

import io
import os
import re

P = os.path.expanduser('~/maps/slam_wild.yaml')
s = io.open(P, encoding='utf-8').read()

want = {
    'do_loop_closing': 'false',
    'correlation_search_space_dimension': '0.20',
    'correlation_search_space_resolution': '0.01',
    'correlation_search_space_smear_deviation': '0.03',
    'minimum_time_interval': '0.20',
    'minimum_travel_distance': '0.20',
    'minimum_travel_heading': '0.20',
    'min_laser_range': '0.15',
    'max_laser_range': '8.0',
    'scan_buffer_size': '20',
    'use_scan_matching': 'true',
}

lines = s.split('\n')
seen = set()
out = []
for line in lines:
    m = re.match(r'^(\s*)([A-Za-z_][A-Za-z0-9_]*)\s*:\s*(.*)$', line)
    if m:
        key = m.group(2)
        if key in want:
            out.append('%s: %s' % (key, want[key]))
            seen.add(key)
            continue
    out.append(line)

missing = [k for k in want if k not in seen]
if missing:
    if out and out[-1].strip() == '':
        out.pop()
    out.append('')
    out.append('# tuned for the competition venue (cluttered, sparse scan)')
    for k in missing:
        out.append('%s: %s' % (k, want[k]))

io.open(P, 'w', encoding='utf-8', newline='\n').write('\n'.join(out) + '\n')
print('tuned %s' % P)
print('  ' + ', '.join('%s=%s' % (k, want[k]) for k in want))
