#!/usr/bin/env bash
# Start the camera with the calibrated intrinsics, then the QR node.
# Kept in a file on purpose: pkill patterns written directly on an ssh command
# line match the ssh command itself and kill the session.
set +u

source /opt/ros/jazzy/setup.bash
source "$HOME/lidar_ros_ws/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-20}"
CALI="file://$HOME/.ros/camera_info/camera.yaml"

pkill -f 'camera_ros/camera_nod[e]' 2>/dev/null
pkill -f 'qr_scanner/qr_nod[e]' 2>/dev/null
pkill -f 'roscor[e]' 2>/dev/null
sleep 2

setsid nohup ros2 run camera_ros camera_node --ros-args \
    -p width:=640 -p height:=480 -p format:=RGB888 \
    -p camera_info_url:="$CALI" > /tmp/cam.log 2>&1 < /dev/null &
sleep 9

setsid nohup ros2 run qr_scanner qr_node > /tmp/qrnode.log 2>&1 < /dev/null &
sleep 10

echo "== camera_info k[0]:"
timeout 8 ros2 topic echo --once /camera/camera_info 2>/dev/null | sed -n '/^k:/,/^[a-z]/p' | head -4
echo "== qr_node log:"
grep -E 'listening|falling back|detected' /tmp/qrnode.log | tail -4
