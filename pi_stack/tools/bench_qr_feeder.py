"""Bench feeder: text codes + synthetic plate geometry, no camera needed.

Keeps the mission moving on the bench:
  * /qr_detected  -- rack plate codes (the node ignores the ones it is not at),
                     START until the run begins, END only once 4 racks are in.
  * /qr_detection -- plate geometry for the rack the robot is actually facing,
                     computed from /odom and game_params.yaml.

Run with the ROS environment sourced (rclpy), e.g.
    source /opt/ros/jazzy/setup.bash && python3 qr_feeder.py
"""
import json
import math
import re

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from nav_msgs.msg import Odometry

LOG = '/home/rsi-bd-11/dase7503/logs/game_manager.log'
PARAMS = '/home/rsi-bd-11/lidar_ros_ws/install/game_manager/share/game_manager/config/game_params.yaml'
TAGS = {'A': 'RACKA_4X6M', 'B': 'RACKB_7K2P', 'C': 'RACKC_9Q1L', 'D': 'RACKD_3W8N'}


def load_params(path):
    out, in_block = {}, False
    with open(path, 'r', errors='replace') as fh:
        for line in fh:
            if line.startswith('game_manager:'):
                in_block = True
                continue
            if in_block:
                if line and not line[0].isspace():
                    break
                m = re.match(r'\s+([A-Za-z0-9_]+):\s*([^#]+)', line)
                if m:
                    out[m.group(1)] = m.group(2).strip().strip('"\'')
    return out


def tail(n=400):
    try:
        with open(LOG, 'r', errors='replace') as fh:
            return fh.readlines()[-n:]
    except OSError:
        return []


class F(Node):
    def __init__(self):
        super().__init__('qr_feeder')
        self.p = load_params(PARAMS)
        self.qr = self.create_publisher(String, '/qr_detected', 10)
        self.det = self.create_publisher(String, '/qr_detection', 10)
        self.pose = None
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_timer(0.1, self.geometry)
        self.create_timer(0.35, self.texts)

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, yaw)

    def _plate(self, key):
        cx = float(self.p[f'rack_{key}_cx'])
        cy = float(self.p[f'rack_{key}_cy'])
        to_c = float(self.p.get('plate_to_center', 0.074))
        face = float(self.p.get('rack_front_yaw', 0.0))
        return cx + to_c * math.cos(face), cy + to_c * math.sin(face)

    def geometry(self):
        if self.pose is None:
            return
        x, y, yaw = self.pose
        cam_fwd = float(self.p.get('camera_forward', 0.1086))
        cx = x + cam_fwd * math.cos(yaw)
        cy = y + cam_fwd * math.sin(yaw)
        best = None
        for key in TAGS:
            try:
                px, py = self._plate(key)
            except KeyError:
                continue
            dx, dy = px - cx, py - cy
            fwd = dx * math.cos(yaw) + dy * math.sin(yaw)
            left = -dx * math.sin(yaw) + dy * math.cos(yaw)
            if not (0.05 < fwd < 0.85):
                continue
            bearing = math.atan2(left, fwd)
            if abs(bearing) > 0.40:
                continue
            if best is None or abs(bearing) < abs(best[0]):
                best = (bearing, key, fwd, left)
        if best is None:
            return
        bearing, key, fwd, left = best
        self.det.publish(String(data=json.dumps({
            'text': TAGS[key], 'fwd': round(fwd, 4), 'left': round(left, 4),
            'up': 0.1008, 'bearing': round(bearing, 4),
            'size_px': int(50.0 * 990.0 / max(0.05, fwd)),
        })))

    def texts(self):
        text = ''.join(tail())
        started = 'START scanned' in text
        got = [int(v) for v in re.findall(r'shipment delivered \((\d+) total', text)]
        for tag in TAGS.values():
            self.qr.publish(String(data=tag))
        if not started:
            self.qr.publish(String(data='START'))
        elif got and max(got) >= 4:
            self.qr.publish(String(data='END'))


rclpy.init()
rclpy.spin(F())
