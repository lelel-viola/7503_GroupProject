#!/usr/bin/env bash
# Grab one frame from /camera/image_raw to /tmp/peek.jpg (no webview needed).
set +u
source /opt/ros/jazzy/setup.bash
source "$HOME/lidar_ros_ws/install/setup.bash"
source "$HOME/camera_ws/install3/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-20}"
timeout 25 python3 - <<'PY'
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
import cv2, numpy as np

rclpy.init()
n = Node('peek')
done = {}

def cb(msg):
    img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
    if msg.encoding == 'rgb8':
        img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    cv2.imwrite('/tmp/peek.jpg', img)
    done['ok'] = True

n.create_subscription(Image, '/camera/image_raw', cb, qos_profile_sensor_data)
while not done and rclpy.ok():
    rclpy.spin_once(n, timeout_sec=1.0)
print('saved' if done else 'no frame')
rclpy.shutdown()
PY
ls -la /tmp/peek.jpg 2>/dev/null | awk '{print $5}'
