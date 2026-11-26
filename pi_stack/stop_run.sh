#!/bin/bash
# stop everything that can move the chassis
for i in 1 2 3 4 5; do
    curl -s -m 1 -X POST -H 'Content-Type: application/json' \
        -d '{"vx":0,"vy":0,"wz":0}' http://127.0.0.1:8097/drive > /dev/null 2>&1
    sleep 0.2
done
pkill -9 -f 'mission_supervisor' 2>/dev/null
pkill -9 -f 'install/game_manager/[l]ib' 2>/dev/null
pkill -9 -f 'game_manager/game_manager --ros-args' 2>/dev/null
pkill -9 -f 'ros2 launch game_manager' 2>/dev/null
pkill -9 -f 'tools/lidar_pose.py' 2>/dev/null
pkill -9 -f 'remote_field.sh' 2>/dev/null
sleep 2
echo "== left running =="
pgrep -af 'game_manager|lidar_pose|mission_supervisor|remote_field' | head -5
echo "== wheels =="
curl -s -m 4 http://127.0.0.1:8097/telemetry.json | python3 -c "import sys,json;d=json.load(sys.stdin);print('odom',d.get('odom'));print('mission',d.get('mission'));print('rates',d.get('rates'))"
