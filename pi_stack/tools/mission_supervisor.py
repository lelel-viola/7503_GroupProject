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
        self._last_tag = {}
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
        # /odom is odometry in the odom frame.  Ever since the lidar took over
        # map->odom the two frames are metres apart, so reading /odom as a field
        # pose put the supervisor at the origin while the robot sat on the pad
        # (05:16 run: "pose (0.265, 0.087)" and a bogus START-plate nag).
        self._tf = None
        self._tf_listener = None
        self._odom_raw = None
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
            try:
                from tf2_ros import Buffer, TransformListener
                self._tf = Buffer()
                self._tf_listener = TransformListener(self._tf, self)
            except Exception as exc:            # pragma: no cover
                self.get_logger().warn(f'no tf2 ({exc}); /odom will be used raw')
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
        if state == 'DONE':
            self._done = True

    def _on_score(self, msg):
        self.get_logger().info(f'[{self._elapsed():6.1f}s] score {msg.data}')

    def _on_odom(self, msg):
        self._on_pose(msg, from_odom=True)

    def _in_map(self, x, y, yaw, from_odom):
        """Turn an odom-frame pose into a field pose via map->odom."""
        if not from_odom or self._tf is None:
            return (x, y, yaw)
        try:
            tr = self._tf.lookup_transform('map', 'odom', rclpy.time.Time())
        except Exception:
            return (x, y, yaw)          # the lidar has not published yet
        t = tr.transform.translation
        q = tr.transform.rotation
        oyaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        c, s = math.cos(oyaw), math.sin(oyaw)
        return (t.x + c * x - s * y,
                t.y + s * x + c * y,
                (oyaw + yaw + math.pi) % (2.0 * math.pi) - math.pi)

    def _on_pose(self, msg, from_odom=False):
        pose = msg.pose.pose
        q = pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self._pose = self._in_map(pose.position.x, pose.position.y, yaw, from_odom)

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

    def _plate_visible(self, px, py, rng=0.80, half_angle=0.31):
        """True when a plate at (px, py) sits inside the camera cone.

        The real qr_node only sees what the Pi camera sees.  The chessboard run put
        fx at 990 px on a 640 px frame, so the horizontal half angle is
        atan(320/990) = 0.31 rad and the vertical one atan(240/982) = 0.24 rad.
        """
        if self._pose is None:
            # Without a pose we cannot say what the camera sees.  Saying "visible"
            # here is what let END land before the robot had driven to the plate.
            return False
        x, y, yaw = self._pose
        cam_x = x + float(self._params.get('camera_forward', 0.1086)) * math.cos(yaw)
        cam_y = y + float(self._params.get('camera_forward', 0.1086)) * math.sin(yaw)
        dx, dy = px - cam_x, py - cam_y
        fwd = dx * math.cos(yaw) + dy * math.sin(yaw)
        left = -dx * math.sin(yaw) + dy * math.cos(yaw)
        if fwd < 0.10 or math.hypot(dx, dy) > rng:
            return False
        return abs(math.atan2(left, fwd)) <= half_angle

    def _plate_xy(self, name):
        try:
            return (float(self._params[f'{name}_x']), float(self._params[f'{name}_y']))
        except KeyError:
            return None

    def _rack_plate(self, rack):
        if not rack:
            return None
        key = rack.lower()
        try:
            cx = float(self._params[f'rack_{key}_cx'])
            cy = float(self._params[f'rack_{key}_cy'])
            off = float(self._params['plate_to_center'])
        except KeyError:
            return None
        face = float(self._params.get('rack_front_yaw', 0.0))
        return (cx + off * math.cos(face), cy + off * math.sin(face))

    def _send_rack_qr(self):
        if self._active_rack is None:
            self.get_logger().warning('no rack claimed for WAIT_RACK_QR')
            return
        tag = RACK_TAGS.get(self._active_rack, f'RACK{self._active_rack}_TEST')
        self._active_tag = tag
        # Keep _active_rack: _tick needs the same rack to test the cone on the
        # next 2 s repeat.  _on_state clears it when the state moves on.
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
        now = self._elapsed()
        # Discovery on the bench takes several seconds, and these are volatile
        # topics: a single shot can land before the node is matched.  So repeat
        # the tag every 2 s for as long as the state machine still asks for it
        # and the plate is genuinely inside the camera cone.
        if self._state in (None, 'IDLE', 'WAIT_START'):
            # /game_state only fires on change, so a supervisor that comes up after
            # the node is already waiting sees nothing: treat "no state yet" as
            # "waiting for START" and keep offering the tag.
            plate = self._plate_xy('start_qr')
            if plate is not None and self._plate_visible(*plate):
                self._repeat('START', now, self._send)
                self._started = True
            else:
                self._nag('START', now, 'START plate not in view yet (pose %s, plate %s); the sweep must find it' % (self._pose, plate))
        elif self._state == 'WAIT_RACK_QR':
            if self._active_rack is None and self._rack_index < len(self._rack_order):
                # Claim the next rack as soon as the node starts looking for it:
                # the cone test needs a plate, and the plate needs a rack.  The
                # index advances here, not on send, or every rack after the first
                # would keep reporting the first one.
                self._active_rack = self._rack_order[self._rack_index]
                self._rack_index += 1
            plate = self._rack_plate(self._active_rack)
            if plate is not None and self._plate_visible(*plate):
                self._repeat('RACK', now, self._send_rack_qr)
            else:
                self._nag('RACK', now,
                          f'rack {self._active_rack} plate not in view; holding the tag')
        elif self._state == 'WAIT_END_QR':
            plate = self._plate_xy('end_qr')
            if plate is not None and self._plate_visible(*plate):
                self._repeat('END', now, self._send)
            else:
                self._nag('END', now, 'END plate not in view; holding the tag')
        if self._done or self._elapsed() > self._timeout:
            raise SystemExit

    def _repeat(self, tag, now, fn):
        if now - self._last_tag.get(tag, -99.0) < 2.0:
            return
        self._last_tag[tag] = now
        fn(tag) if tag == 'END' or tag == 'START' else fn()

    def _nag(self, tag, now, line):
        if now - self._last_tag.get('nag' + tag, -99.0) < 6.0:
            return
        self._last_tag['nag' + tag] = now
        self.get_logger().info(f'[{now:6.1f}s] {line}')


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
