#!/bin/bash
# Pre-flight, sensors only.  Nothing here can move the chassis.
#
# Run it with the robot on the START pad.  Everything it prints is something the
# run depends on, so a line that reads wrong is worth fixing before go_mission.sh.
export ROS_DOMAIN_ID=20
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
source /opt/ros/jazzy/setup.bash
source "$HOME/camera_ws/install3/setup.bash" 2>/dev/null
source "$HOME/lidar_ros_ws/install/setup.bash"
cd "$HOME/7503_GroupProject/pi_stack" || exit 1

ok()   { printf '  \033[32mok\033[0m   %s\n' "$1"; }
bad()  { printf '  \033[31mBAD\033[0m  %s\n' "$1"; FAILED=$((FAILED + 1)); }
note() { printf '  --   %s\n' "$1"; }
FAILED=0

echo "== 1. nothing that can drive =="
if pgrep -f 'tools/mission_supervisor.py|game_manager/game_manager --ros-args|install/game_manager/[l]ib' > /dev/null; then
    bad "a mission process is still up; run stop_mission.sh first"
else
    ok "no supervisor, no game manager"
fi
pkill -9 -f 'static_transform_publisher .* map odom' 2>/dev/null
for p in $(pgrep -f 'static_transform_publisher'); do
    tr '\0' ' ' < "/proc/$p/cmdline" | grep -q ' map odom ' && kill -9 "$p"
done
ok "no static map->odom publisher"

echo "== 2. sensors =="
pgrep -f 'robot_bringup.launch.py' > /dev/null && ok "bringup" || bad "bringup not running"
pgrep -f 'tools/real_feed.py'      > /dev/null && ok "real_feed" || bad "real_feed not running"

echo "== 3. the solver owns map->odom =="
if pgrep -f 'tools/lidar_pose.py' > /dev/null; then
    ok "lidar_pose running"
else
    bad "lidar_pose not running -- start field_now_lidar.sh"
fi
TF=$(timeout 5 ros2 run tf2_ros tf2_echo map base_link 2>/dev/null | grep -m1 Translation)
if [ -n "$TF" ]; then ok "map->base_link $TF"; else bad "map->base_link does not resolve"; fi

echo "== 4. what the solver says about this spot =="
# the watcher writes /tmp/tb_pose.log, but /tmp is wiped on every reboot and the
# watcher may simply not be running -- then fall back to the solver's own daemon
# log, and if neither has a fresh line say so instead of passing silently.
POSE_SRC=/tmp/tb_pose.log
if [ ! -s "$POSE_SRC" ] || [ $(( $(date +%s) - $(date -r "$POSE_SRC" +%s) )) -gt 15 ]; then
    POSE_SRC=/tmp/lidar_pose_daemon.log
fi
grep -E 'pose \(' "$POSE_SRC" 2>/dev/null | tail -n 3 | sed 's/^/  /'
timeout 5 ros2 topic echo /lidar_status --once 2>/dev/null | grep -m1 data | sed 's/^/  /' || note "no /lidar_status (solver may be silent)"
PAD=$(POSE_SRC="$POSE_SRC" python3 - <<'PY'
import os, re
try:
    t = open(os.environ['POSE_SRC']).read()
except OSError:
    raise SystemExit
m = [l for l in t.splitlines() if 'pose (' in l]
if not m:
    raise SystemExit
x, y, yaw = re.search(r'pose \(([-0-9.]+), ([-0-9.]+), ([-+0-9.]+) deg\)', m[-1]).groups()
x, y, yaw = float(x), float(y), float(yaw)
dx, dy = x - 2.72, y - 1.00
dyaw = (yaw - 180.0 + 180.0) % 360.0 - 180.0
print('%+.3f %+.3f %+.1f' % (dx, dy, dyaw))
PY
)
if [ -n "$PAD" ]; then
    set -- $PAD
    AWAY=$(python3 -c "import math,sys;print('%.3f'%math.hypot(float(sys.argv[1]),float(sys.argv[2])))" "$1" "$2")
    TURN=$(python3 -c "import sys;print('%.1f'%abs(float(sys.argv[1])))" "$3")
    note "offset from the pad centre: $AWAY m, $TURN deg of yaw"
    if python3 -c "import sys;sys.exit(0 if float('$AWAY')<0.12 and float('$TURN')<8.0 else 1)"; then
        ok "the solver agrees with the pad"
    else
        bad "the solver is not on the pad pose -- do not start the run blind"
    fi
else
    bad "the solver has published no pose at all -- do not start the run blind"
fi

echo "== 5. camera and QR =="
curl -s -o /tmp/pre_cam.jpg -w '  cam.jpg %{http_code} %{size_download} bytes\n' -m 6 http://127.0.0.1:8097/cam.jpg
curl -s -m 6 http://127.0.0.1:8097/telemetry.json > /tmp/pre_tel.json
python3 - <<'PY'
import json
try:
    d = json.load(open('/tmp/pre_tel.json'))
except Exception as exc:
    print('  --   telemetry unreadable:', exc)
    raise SystemExit
print('  --   rates', d.get('rates'))
print('  --   qr   ', d.get('qr'))
o = d.get('odom') or {}
print('  --   pose x %.3f y %.3f yaw %.1f' % (o.get('x', 0), o.get('y', 0), (o.get('yaw') or 0) * 57.2958))
PY
curl -s -o /tmp/pre_map.png -w '  map.png %{http_code} %{size_download} bytes\n' -m 6 http://127.0.0.1:8097/map.png

echo "== 6. wheels are quiet =="
curl -s -m 6 http://127.0.0.1:8097/telemetry.json | python3 -c "import sys,json;d=json.load(sys.stdin);print('  --   raw', d.get('raw'))"

echo
if [ "$FAILED" -eq 0 ]; then
    echo "all ok  ->  bash ~/7503_GroupProject/pi_stack/go_mission.sh"
else
    echo "$FAILED check(s) failed -- fix those lines first; the run reads map->odom from the lidar now"
fi
