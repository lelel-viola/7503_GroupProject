#!/usr/bin/env python3
"""Drive a desk rehearsal of the whole mission.

Publishes the QR payloads a real field would provide: START at the beginning,
RACKx_<tag> whenever game_manager is waiting at a rack, and END at the end.
It also logs every /game_state transition with a timestamp, so the rehearsal
produces a timeline that can be compared with the 3-minute limit.

Run game_manager first, then this script:

    ros2 run game_manager game_manager
    python3 tools/mission_supervisor.py

The script exits when the state reaches DONE or after --timeout seconds.
"""

import argparse
import json
import math
import os
import sys
import time

import rclpy
import yaml
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32, String

RACK_TAGS = {
    'A': 'RACKA_4X6M',
    'B': 'RACKB_7K2P',
    'C': 'RACKC_9Q1L',
    'D': 'RACKD_3W8N',
}


def _load_node_params(path):
    """game_params.yaml as the game_manager sees it (node name stripped)."""
    with open(path, 'r', encoding='utf-8') as handle:
        doc = yaml.safe_load(handle)
    for value in doc.values():
        if isinstance(value, dict) and 'ros__parameters' in value:
            return value['ros__parameters']
    return doc


class Supervisor(Node):
    def __init__(self, rack_order, timeout, geometry=False,
                 params_path='/home/rsi-bd-11/lidar_ros_ws/install/game_manager'
                             '/share/game_manager/config/game_params.yaml'):
        super().__init__('mission_supervisor')
        self._rack_order = rack_order
        self._rack_index = 0
        self._timeout = timeout
        self._start = time.monotonic()
        self._started = False
        self._last_start = -99.0
        self._state = None
        self._state_since = None
        self._done = False

        self._qr_pub = self.create_publisher(String, '/qr_detected', 10)

        # Optional synthetic plate geometry: a bench rehearsal has no camera, so
        # game_manager would fall back to the nominal rack centre and the dock
        # would time out.  With --geometry the supervisor fakes /qr_detection
        # from the AMCL pose and the known rack centres, which is enough for the
        # whole state machine to run end to end without any hardware.
        self._geometry = geometry
        self._params = {}
        self._pose = None
        self._active_tag = None
        self._active_rack = None
        if geometry:
            self._params = _load_node_params(params_path)
            self._det_pub = self.create_publisher(String, '/qr_detection', 10)
            # AMCL only publishes /amcl_pose once it has a scan, and a desk run
            # has no lidar, so /odom (fake_base) is the usual source here.
            self.create_subscription(
                PoseWithCovarianceStamped, '/amcl_pose', self._on_pose, 10)
            self.create_subscription(
                Odometry, '/odom', self._on_odom, 10)
            self.create_timer(0.25, self._publish_geometry)
            self.get_logger().info(
                f'synthetic /qr_detection on ({params_path})')
        self.create_subscription(String, '/game_state', self._on_state, 10)
        self.create_subscription(Int32, '/game_score', self._on_score, 10)
        self.create_timer(0.2, self._tick)

        self.get_logger().info(
            f'supervisor up, rack order {rack_order}, timeout {timeout}s')

    def _elapsed(self):
        return time.monotonic() - self._start

    def _on_state(self, msg):
        state = msg.data
        if state == self._state:
            return
        now = self._elapsed()
        if self._state is not None and self._state_since is not None:
            held = now - self._state_since
        else:
            held = 0.0
        self.get_logger().info(
            f'[{now:6.1f}s] {self._state} -> {state} '
            f'(previous state held {held:.1f}s)')
        self._state = state
        self._state_since = now

        if state not in ('WAIT_RACK_QR', 'DOCK_RACK'):
            self._active_tag = None
            self._active_rack = None
        if state == 'WAIT_RACK_QR':
            self._send_rack_qr()
        elif state == 'WAIT_END_QR':
            self._send('END')
        elif state == 'DONE':
            self._done = True

    def _on_score(self, msg):
        self.get_logger().info(f'[{self._elapsed():6.1f}s] score {msg.data}')

    def _on_odom(self, msg):
        self._on_pose(msg)

    def _on_pose(self, msg):
        pose = msg.pose.pose
        q = pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self._pose = (pose.position.x, pose.position.y, yaw)

    def _publish_geometry(self):
        if not self._geometry or self._pose is None:
            return
        if self._active_tag is None or self._active_rack is None:
            return
        key = self._active_rack.lower()
        try:
            cx = float(self._params[f'rack_{key}_cx'])
            cy = float(self._params[f'rack_{key}_cy'])
            plate_to_center = float(self._params['plate_to_center'])
            camera_forward = float(self._params['camera_forward'])
        except KeyError:
            return
        face = float(self._params.get('rack_front_yaw', 0.0))
        plate_x = cx + plate_to_center * math.cos(face)
        plate_y = cy + plate_to_center * math.sin(face)
        x, y, yaw = self._pose
        cam_x = x + camera_forward * math.cos(yaw)
        cam_y = y + camera_forward * math.sin(yaw)
        dx, dy = plate_x - cam_x, plate_y - cam_y
        fwd = dx * math.cos(yaw) + dy * math.sin(yaw)
        left = -dx * math.sin(yaw) + dy * math.cos(yaw)
        if fwd < 0.05:
            return
        self._det_pub.publish(String(data=json.dumps({
            'text': self._active_tag,
            'fwd': round(fwd, 4),
            'left': round(left, 4),
            'bearing': round(math.atan2(left, fwd), 4),
            'stamp': self._elapsed(),
        })))

    def _send_rack_qr(self):
        if self._rack_index >= len(self._rack_order):
            self.get_logger().warning('no racks left but WAIT_RACK_QR entered')
            return
        rack = self._rack_order[self._rack_index]
        self._rack_index += 1
        tag = RACK_TAGS.get(rack, f'RACK{rack}_TEST')
        self._active_tag = tag
        self._active_rack = rack
        self._send(tag)

    def _send(self, payload):
        # Wait for the subscriber so the first QR is not lost to discovery.
        for _ in range(50):
            if self._qr_pub.get_subscription_count() > 0:
                break
            time.sleep(0.1)
        # Publish a few times: game_manager comes up a minute after the agent,
        # so a single shot can land before its subscription is matched.
        for _ in range(3):
            self._qr_pub.publish(String(data=payload))
            time.sleep(0.4)
        self.get_logger().info(f'[{self._elapsed():6.1f}s] sent {payload}')

    def _tick(self):
        # The node comes up long after this process, and a one-shot START is easy
        # to miss while discovery is still settling: repeat it for the first
        # minute until a rack is queued.
        if self._elapsed() > 3.0 and self._elapsed() < 63.0:
            now = self._elapsed()
            if now - self._last_start > 10.0:
                self._last_start = now
                self._send('START')
                self._started = True
        if self._done or self._elapsed() > self._timeout:
            raise SystemExit


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--rack-order', default='A,B,C,D')
    parser.add_argument('--timeout', type=float, default=200.0)
    parser.add_argument('--geometry', action='store_true',
                        default=bool(os.environ.get('SUPERVISOR_GEOMETRY')),
                        help='fake /qr_detection from the AMCL pose: no camera '
                             'needed, for desk rehearsals '
                             '(also enabled by SUPERVISOR_GEOMETRY=1)')
    parser.add_argument('--params', default=(
        '/home/rsi-bd-11/lidar_ros_ws/install/game_manager/share/game_manager'
        '/config/game_params.yaml'),
        help='game_params.yaml used by --geometry')
    args = parser.parse_args()

    rclpy.init()
    node = Supervisor(args.rack_order.split(','), args.timeout,
                      geometry=args.geometry, params_path=args.params)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
