#!/bin/bash
# One-off: is the 640x480 stream a SCALE of the full sensor or a CROP?
# Take a 1280x720 snapshot, then restore the 640x480 node.  Process names only
# appear inside this file, so the pkill patterns never match the caller's argv.
set -u
. ~/dase7503/bin/env.sh
cd ~/7503_GroupProject || exit 1

stop_cams() {
  pkill -f "camera_calibrate" 2>/dev/null
  pkill -f "camera_webview" 2>/dev/null
  ros2 node kill /camera 2>/dev/null
  pkill -f "camera_node" 2>/dev/null
  sleep 3
}

snap_at() {   # $1 = width, $2 = height, $3 = out file
  ros2 run camera_ros camera_node --ros-args -p width:=$1 -p height:=$2 \
        -p format:=RGB888 > /tmp/cam_$1.log 2>&1 &
  sleep 11
  ros2 run image_transport republish raw in:=/camera/image_raw out:=/img > /dev/null 2>&1 &
  python3 - "$1" "$3" <<'PY'
import sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
import cv2
w, out = sys.argv[1], sys.argv[2]
rclpy.init()
n = Node('snapper')
box = {}
def cb(m):
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
    box['img'] = cv2.cvtColor(a, cv2.COLOR_RGB2BGR)
n.create_subscription(Image, '/camera/image_raw', cb, qos_profile_sensor_data)
t0 = time.time()
while 'img' not in box and time.time() - t0 < 15:
    rclpy.spin_once(n, timeout_sec=0.2)
if 'img' in box:
    cv2.imwrite(out, box['img'])
    print(f'{w}: wrote {out} {box["img"].shape[1]}x{box["img"].shape[0]}')
else:
    print(f'{w}: no frame')
n.destroy_node(); rclpy.shutdown()
PY
  pkill -f "camera_node" 2>/dev/null
  sleep 3
}

stop_cams
snap_at 640 /tmp/snap640.png
snap_at 1280 /tmp/snap1280.png
echo "== 640 vs 1280 done"
ls -la /tmp/snap640.png /tmp/snap1280.png 2>/dev/null | awk '{print $5, $9}'
