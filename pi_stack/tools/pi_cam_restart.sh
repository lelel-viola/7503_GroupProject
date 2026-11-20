#!/usr/bin/env bash
# Restart the camera + QR node, with a settle delay so libcamera releases the
# ISP pipeline cleanly.  Run from a file: pkill patterns on an ssh command line
# match the ssh command itself and kill the session.
set +u

source /opt/ros/jazzy/setup.bash
source "$HOME/lidar_ros_ws/install/setup.bash"
# camera_ros lives in camera_ws (patched libcamera 0.7.2 build); without this
# overlay ros2 run picks a binary linked against the old system libcamera and
# aborts with "no cameras available".
source "$HOME/camera_ws/install3/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-20}"
CALI="file://$HOME/.ros/camera_info/camera.yaml"

echo "== before:"; pgrep -af 'camera_nod[e]|qr_nod[e]' | head -6
pkill -9 -f 'camera_ros/camera_nod[e]' 2>/dev/null
pkill -9 -f 'camera_ros/camera_node --ros-args' 2>/dev/null
pkill -9 -f 'qr_scanner/qr_nod[e]' 2>/dev/null
sleep 6
echo "== after kill:"; pgrep -af 'camera_nod[e]' | head -3

# camera_info_url made camera_node abort with "no cameras available", so the
# intrinsics live in qr_node's --hfov default (0.625 rad) instead.
setsid nohup ros2 run camera_ros camera_node --ros-args \
    -p width:=640 -p height:=480 -p format:=RGB888 > /tmp/cam.log 2>&1 < /dev/null &
sleep 10
echo "== cam log:"; tail -3 /tmp/cam.log
echo "== devices:"; ls /dev/video* 2>/dev/null | head -3

setsid nohup ros2 run qr_scanner qr_node --repeat --repeat-interval 1.0 > /tmp/qrnode.log 2>&1 < /dev/null &
sleep 8
echo "== qr log:"; grep -E 'listening|falling back|detected' /tmp/qrnode.log | tail -3
