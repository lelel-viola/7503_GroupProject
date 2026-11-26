#!/bin/bash
# Stop everything that can move the chassis.  Five zero-velocity publishes first,
# because the serial driver keeps the last command for 0.5 s.
export ROS_DOMAIN_ID=20
echo "== zero the wheels =="
for i in 1 2 3 4 5; do
    timeout 3 ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
        '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}' > /dev/null 2>&1
    sleep 0.2
done
echo "== stop the mission =="
pkill -9 -f 'tools/mission_supervisor.py' 2>/dev/null
pkill -9 -f 'install/game_manager/[l]ib' 2>/dev/null
pkill -9 -f 'game_manager/game_manager --ros-args' 2>/dev/null
pkill -9 -f 'ros2 launch game_manager' 2>/dev/null
sleep 2
echo "== left running (sensors kept alive on purpose) =="
pgrep -af 'robot_bringup|tools/lidar_pose.py|tools/real_feed.py|game_manager' | sed 's/^/  /'
echo "== wheels are quiet =="
curl -s -m 6 http://127.0.0.1:8097/telemetry.json > /tmp/tel_stop.json
python3 - <<'PY'
import json
d = json.load(open('/tmp/tel_stop.json'))
print('odom', d.get('odom'))
print('raw ', d.get('raw'))
print('mission', d.get('mission'))
PY
