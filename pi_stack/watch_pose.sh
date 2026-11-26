#!/bin/bash
# Log the pose the mission is actually driving to, once a second, so a bad fix
# can be found afterwards instead of guessed at.  Read-only: no topic is written.
export ROS_DOMAIN_ID=20
source /opt/ros/jazzy/setup.bash
source "$HOME/lidar_ros_ws/install/setup.bash"

OUT=${1:-/tmp/tb_watch.log}
: > "$OUT"
echo "# t  pose_x  pose_y  pose_yaw  lidar_x  lidar_y  lidar_yaw  state  score  vx  wz" >> "$OUT"

for i in $(seq 1 1800); do
    curl -s -m 4 http://127.0.0.1:8097/telemetry.json > /tmp/watch_tel.json 2>/dev/null || { sleep 1; continue; }
    python3 - "$OUT" <<'PY'
import json, sys, time
try:
    d = json.load(open('/tmp/watch_tel.json'))
except Exception:
    raise SystemExit
o = d.get('odom') or {}
l = d.get('lidar') or {}
m = d.get('mission') or {}
r = d.get('raw') or {}
row = '%.1f %.3f %.3f %.1f %s %s %s %s %s %.3f %.3f' % (
    time.time(),
    o.get('x', 0.0), o.get('y', 0.0), (o.get('yaw') or 0.0) * 57.2958,
    ('%.3f' % l['x']) if l else '-', ('%.3f' % l['y']) if l else '-',
    ('%.1f' % (l['yaw'] * 57.2958)) if l else '-',
    m.get('state'), m.get('score'),
    r.get('vx', 0.0), r.get('wz', 0.0))
open(sys.argv[1], 'a').write(row + '\n')
PY
    sleep 1
done
