#!/bin/bash
# Full mission with the LIDAR owning map->odom.
#
# What changes against field_now.sh:
#   field_now.sh runs remote_field.sh, whose WALL_FIX branch (default 0) pins
#   map->odom on a static_transform_publisher at the pad pose.  That anchor
#   never moves, so wheel slip and push-by-hand stay in the estimate forever.
#   Here the anchor is replaced by tools/lidar_pose.py --publish, which fits the
#   four field barriers every sweep and writes map->odom itself.
#
# Order matters: the solver must be up BEFORE the game manager, otherwise the
# manager boots with no map->odom and falls back to raw odometry.
#
# Measured 2026-11-26 03:44, chassis in the north-east corner:
#   lidar pose (2.797, 1.843, -178.0), 2 walls, jump-free, 1 cm repeatability.
set -x
export ROS_DOMAIN_ID=20
source /opt/ros/jazzy/setup.bash
source "$HOME/camera_ws/install3/setup.bash" 2>/dev/null
source "$HOME/lidar_ros_ws/install/setup.bash"

# 1. tear the old stack down
pkill -9 -f 'mission_supervisor' 2>/dev/null
pkill -9 -f 'install/game_manager/[l]ib' 2>/dev/null
pkill -9 -f 'game_manager/game_manager --ros-args' 2>/dev/null
pkill -9 -f 'ros2 launch game_manager' 2>/dev/null
pkill -9 -f 'tools/lidar_pose.py' 2>/dev/null
pkill -9 -f 'remote_field.sh' 2>/dev/null
sleep 2

# 2. the static pad anchor must NOT come back -- if it does, two publishers
#    fight over map->odom and the manager sees them alternate
pkill -9 -f 'static_transform_publisher .* map odom' 2>/dev/null
for p in $(pgrep -f 'static_transform_publisher'); do
    if tr '\0' ' ' < "/proc/$p/cmdline" | grep -q ' map odom '; then kill -9 "$p"; fi
done
rm -f /dev/shm/fastrtps_* 2>/dev/null
sleep 1

cd "$HOME/7503_GroupProject/pi_stack" || exit 1

# 3. sensors + camera feed (bringup is already up when run twice, harmless)
if ! pgrep -f 'robot_bringup.launch.py' > /dev/null; then
    setsid nohup ros2 launch robot_bringup robot_bringup.launch.py \
        serial_port:=/dev/esp32 serial_publish_odom:=true publish_odom_tf:=true \
        > /tmp/tb_core.log 2>&1 &
    sleep 10
fi
if ! pgrep -f 'tools/real_feed.py' > /dev/null; then
    setsid nohup python3 tools/real_feed.py --port 8097 > /tmp/tb_feed.log 2>&1 &
    sleep 2
fi

# 4. the lidar writes map->odom from here on
setsid nohup python3 tools/lidar_pose.py --publish --mirror --yaw-deg 90 --frames 8 \
    --off-x 2.72 --off-y 1.00 --off-yaw 180 > /tmp/tb_pose.log 2>&1 &
sleep 12

echo "== map->odom: values must MOVE between the samples (static anchor = frozen) =="
for i in 1 2 3; do
    timeout 4 ros2 run tf2_ros tf2_echo map odom 2>/dev/null | grep -m1 Translation
    sleep 2
done

echo "== only one writer: no static_transform_publisher on map odom =="
pgrep -af 'static_transform_publisher' | grep ' map odom ' && echo "BAD: a static anchor is still running" || echo "ok: no static anchor"

echo "== solver =="
tail -n 3 /tmp/tb_pose.log
timeout 6 ros2 topic echo /lidar_status --once 2>&1 | head -2

# 5. mission stack -- the manager reads map->odom from the TF tree
setsid nohup ros2 launch game_manager game_manager.launch.py use_nav2:=false use_docking:=true \
    direct_drive:=true direct_speed:=0.26 mission_timeout:=600.0 > /tmp/tb_gm.log 2>&1 &
sleep 12
timeout 10 ros2 param set /game_manager pose_reanchor true 2>&1 | tail -n 1

echo "== the manager's own view of where it is =="
sleep 4
curl -s -m 6 http://127.0.0.1:8097/telemetry.json |
    python3 -c "import sys,json;d=json.load(sys.stdin);print('odom',d.get('odom'));print('mission',d.get('mission'));print('rates',d.get('rates'))"

echo "== only start the run when the chassis sits on the START pad =="
echo "   bash ~/7503_GroupProject/pi_stack/go_mission.sh     (supervisor, 900 s)"
echo "== watch: tail -f /tmp/tb_pose.log /tmp/tb_gm.log =="
