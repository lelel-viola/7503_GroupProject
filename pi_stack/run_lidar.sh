#!/bin/bash
# Full mission with the lidar holding the map->odom translation.
#   1. bring the regular stack up (camera, qr, serial, game manager)
#   2. hand map->odom to lidar_pose (mirrored: the sensor is mounted upside down).
#      lidar_pose only corrects while the chassis is on a long drive; docking,
#      lifting and spinning keep the last good transform (2026-11-25: a 0.3 m
#      step during rack C's docking re-aimed every target and the chassis lurched).
#   3. the game manager keeps its QR re-anchor: the QR is the only sensor that
#      measures where a rack really is, and that offset is what puts the hook
#      under the rack instead of 0.2 m past it.
#
# Calibration as of 2026-11-26 01:5x, measured on the pad with a saved frame:
#   * barriers stand on the scoring rectangle, so the model is 0.00/0.00/3.02/2.00
#     (the old -0.15/-0.42/3.25/2.55 was tuned by hand and only fit 4 points)
#   * the mount yaw is 90 deg, not 96.  At 96 a frame taken with the nose at a
#     known 180 solved to 185.75; the solved heading tracks the mount yaw 1:1,
#     so the 5.75 deg belonged to the mount.  90 also matches the sensor's own
#     blind half-plane (+91).
#   * no --pin-yaw any more: the heading comes from the line directions (a
#     length-weighted vote over the four wall normals), so a frame taken with the
#     nose 34 deg off solves to 146 deg from a 180 deg prior.  Verified live at
#     02:15 from the north-east corner: (2.75, 1.80, -142.5), 233 fixes, no
#     rejects, heading steady to 0.15 deg.
#   * --frames 8: per-beam median over 8 sweeps.  A single sweep invents 0.4 m
#     "walls" out of edge clutter; 8 sweeps cut the line rms from 11-14 mm to
#     6-8 mm and stopped the fake lines appearing at all.
set -x
export ROS_DOMAIN_ID=20
source /opt/ros/jazzy/setup.bash
source "$HOME/camera_ws/install3/setup.bash" 2>/dev/null
source "$HOME/lidar_ros_ws/install/setup.bash"

pkill -9 -f 'mission_supervisor' 2>/dev/null
pkill -9 -f 'install/game_manager/[l]ib' 2>/dev/null
pkill -9 -f 'game_manager/game_manager --ros-args' 2>/dev/null
pkill -9 -f 'ros2 launch game_manager' 2>/dev/null
pkill -9 -f 'tools/lidar_pose.py' 2>/dev/null
pkill -9 -f 'remote_field.sh' 2>/dev/null
sleep 2

cd "$HOME/7503_GroupProject/pi_stack" || exit 1
setsid nohup bash ./remote_field.sh > /tmp/field_run.log 2>&1 &
sleep 14

echo "== the stack =="
tail -n 6 /tmp/field_run.log

echo "== hand map->odom to the lidar =="
pkill -9 -f 'static_transform_publisher.*map.*odom' 2>/dev/null
sleep 1
setsid nohup python3 "$HOME/7503_GroupProject/pi_stack/tools/lidar_pose.py" \
    --publish --mirror --yaw-deg 90 --frames 8 \
    --off-x 2.72 --off-y 1.00 --off-yaw 180 \
    > /tmp/lidar_pose.log 2>&1 &
sleep 3

echo "== the game manager keeps its own QR re-anchor =="
timeout 10 ros2 param set /game_manager pose_reanchor true 2>&1 | tail -n 2

echo "== the parameters the running game manager really has =="
for p in stop_range rack_a_x rack_a_via_x rack_a_via_y mission_timeout \
         end_scan_timeout post_clearance narrow_lane_racks; do
    printf '  %-18s ' "$p"
    timeout 6 ros2 param get /game_manager "$p" 2>&1 | tail -n 1
done

echo "== 12 s later =="
sleep 12
tail -n 5 /tmp/lidar_pose.log
curl -s -m 6 http://127.0.0.1:8097/telemetry.json |
    python3 -c "import sys,json;d=json.load(sys.stdin);print('mission',d.get('mission'));print('odom',d.get('odom'));print('qr',d.get('qr'));print('rates',d.get('rates'))"
