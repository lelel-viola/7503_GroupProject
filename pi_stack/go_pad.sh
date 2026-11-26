#!/bin/bash
# 放到垫子上之后的完整流程：重启求解器拿干净种子 -> 起 manager
# 不阻塞：只把四行关键读数打出来，不对它们做判断（要看完整检查用 preflight.sh）
# usage: bash go_pad.sh        重启求解器 + 打印读数，不起 manager
#        bash go_pad.sh run    再做第三步：起 manager（= 开跑）
set -u
cd "$HOME/7503_GroupProject/pi_stack"

echo "== restart the solver so the pad becomes its seed =="
bash pose_daemon.sh >/dev/null 2>&1
sleep 14

echo "== what it says now =="
grep -E 'pose \(' /tmp/lidar_pose_daemon.log | tail -2
curl -s -m 4 http://127.0.0.1:8097/telemetry.json -o /tmp/tel.json 2>/dev/null
python3 - <<'PY'
import json, math, os
try:
    d = json.load(open('/tmp/tel.json'))
except Exception:
    print('  (no telemetry -- is real_feed running?)')
    raise SystemExit(0)
o = d['odom']
dx, dy = o['x'] - 2.72, o['y'] - 1.00
dyaw = math.degrees(math.atan2(math.sin(o['yaw'] - math.pi), math.cos(o['yaw'] - math.pi)))
print('  pose   %.3f %.3f  yaw %+.1f' % (o['x'], o['y'], math.degrees(o['yaw'])))
print('  pad    off %.3f m, %+.1f deg' % (math.hypot(dx, dy), dyaw))
print('  wheels vx %+.4f vy %+.4f wz %+.4f' % (d['raw']['vx'], d['raw']['vy'], d['raw']['wz']))
PY
echo "  static map->odom publisher: $(pgrep -f 'static_transform_publisher.* map odom ' | wc -l)"
echo "  manager already running:    $(pgrep -fc 'install/game_manager/[l]ib|game_manager --game_manager' || true)"

if [ "${1:-}" = "run" ]; then
    echo
    echo "== starting the mission =="
    bash launch_run.sh
else
    echo
    echo "not starting.  run with:  bash ~/7503_GroupProject/pi_stack/go_pad.sh run"
fi
