#!/usr/bin/env python3
"""Chassis driver for ``serial_firmware``: /cmd_vel <-> UART, /odom_raw, /lift_state.

The ESP32-S3 board is flashed with ``serial_firmware`` (see that directory).  It
speaks a tiny ASCII protocol on UART0, which the Pi reaches through the board's
on-board CP2102 bridge, i.e. ``/dev/esp32`` (udev rule in docs/SERIAL.md):

    Pi  -> ESP   V <vx> <vy> <wz>      body velocity, m/s m/s rad/s
                 S <angle>             lift servo S1, degrees
                 Z                     brake now
    ESP -> Pi    O <vx> <vy> <wz>      measured body velocity, 25 Hz
                 L <angle>             servo angle, sent when it changes
                 B <version>           boot banner

This node is the ROS side of that link.  It publishes ``nav_msgs/Odometry`` on
``/odom_raw`` with the frame pair the reference firmware used
(``odom_frame`` -> ``base_footprint``), so ``odom_to_tf.py`` keeps working
unmodified and still produces ``/odom`` plus the ``odom -> base_link`` TF.

No third-party modules: the port is opened with termios, so a bare Pi image is
enough.  Run it instead of the micro-ROS agent + odom_to_tf + lift_bridge:

    ros2 run robot_bringup serial_base.py --ros-args -p port:=/dev/esp32

Check the wiring first with tools/preflight.py and, on the bench,

    ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}}"
    ros2 topic echo /odom_raw --once
    ros2 topic pub --once /lift_cmd std_msgs/msg/String "{data: up}"
"""

import errno
import math
import os
import select
import termios
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import String


class SerialLink:
    """Line-oriented reader/writer on a raw tty, stdlib only."""

    def __init__(self, port, baud, logger):
        self._log = logger
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(self.fd)
        speed = getattr(termios, f'B{baud}', None)
        if speed is None:
            raise ValueError(f'unsupported baud rate {baud}')
        attrs[0] = 0                                  # iflag: raw
        attrs[1] = 0                                  # oflag: raw
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0                                  # lflag: no echo/canon
        attrs[4] = speed
        attrs[5] = speed
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        self._buf = b''

    def write_line(self, text):
        try:
            os.write(self.fd, (text + '\n').encode())
        except OSError as exc:
            if exc.errno not in (errno.EAGAIN, errno.EWOULDBLOCK):
                self._log.warning(f'write failed: {exc}')

    def read_lines(self, timeout=0.02):
        ready, _, _ = select.select([self.fd], [], [], timeout)
        if not ready:
            return []
        try:
            chunk = os.read(self.fd, 4096)
        except OSError as exc:
            if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                return []
            raise
        if not chunk:
            return []
        self._buf += chunk
        while b'\n' in self._buf:
            line, self._buf = self._buf.split(b'\n', 1)
            yield line.decode(errors='replace').strip()

    def close(self):
        try:
            os.close(self.fd)
        except OSError:
            pass


class SerialBase(Node):
    def __init__(self):
        super().__init__('serial_base')
        self.declare_parameter('port', '/dev/esp32')
        self.declare_parameter('baud', 921600)
        self.declare_parameter('cmd_topic', '/cmd_vel')
        self.declare_parameter('odom_topic', '/odom_raw')
        # Bench runs keep the perfect fake_base odometry for Nav2 and only use
        # the wheels/servo for motion: set this to false so the encoder-based
        # odometry does not fight the simulated one.
        self.declare_parameter('publish_odom', True)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('rate', 20.0)
        self.declare_parameter('cmd_timeout', 0.30)
        self.declare_parameter('s1_up', -88)
        self.declare_parameter('s1_down', 95)
        self.declare_parameter('repeat', 3)
        # The chassis is bolted together so that its idea of "forward" is 180 deg
        # from the way the robot is actually pointed: drive it +x and it walks
        # away from the camera.  A 180 deg yaw offset flips x and y but leaves
        # the sign of w alone, which is exactly the trio below.
        #
        # x: measured 2026-11-24 with a box 0.45 m in front of the camera -- with
        #    no flip a W press walked away from it; flipped, +x is where the
        #    camera looks, which is also what game_manager assumes
        #    (camera_forward = +0.1086, strafe_servo commanding +x to close on
        #    the QR plate).
        # y: measured 2026-11-23, +y has to strafe left.
        # w: no flip.  The wz term used to come out mirrored because
        #    chassis_firmware handed its setpoints over as FL, FR, RL, RR while
        #    the motors are wired FL, RL, FR, RR -- fixed in car_motion.c on
        #    2026-11-24 (that is also why the robot used to spin its wheels
        #    without turning).
        self.declare_parameter('invert_vx', True)
        self.declare_parameter('invert_vy', True)
        self.declare_parameter('invert_wz', False)
        # Feedback side: the chassis echoes back the very numbers it was sent, so
        # /odom gets the same per-axis flip as the command (see _on_line).  This
        # flag is an extra uniform flip on top, for a board that reports in a
        # different frame than it accepts.
        self.declare_parameter('invert_odom', False)
        # Command slew limits (units per second).  Big enough to feel immediate,
        # small enough that the four motors come up together.
        self.declare_parameter('slew_v', 0.8)
        self.declare_parameter('slew_w', 4.0)
        # Straight-line trim, rad of yaw per metre travelled.  The wheels are
        # matched to +-1.2 % but the two sides differ by 1.6 %, which turns into
        # 0.0126 rad/s of yaw at 0.146 m/s - about 5 deg of heading per metre,
        # measured with tools/cal_wheel.py.  Positive trims that away by adding
        # -trim*vx to the commanded yaw.  0 = off.
        self.declare_parameter('straight_trim', 0.0)
        # Encoder-to-metres and yaw scale, applied to the odometry only.
        self.declare_parameter('odom_scale_v', 1.0)
        self.declare_parameter('odom_scale_w', 1.0)

        port = self.get_parameter('port').value
        baud = int(self.get_parameter('baud').value)
        self._cmd_topic = self.get_parameter('cmd_topic').value
        self._odom_topic = self.get_parameter('odom_topic').value
        self._publish_odom_ok = bool(
            self.get_parameter('publish_odom').value)
        self._odom_frame = self.get_parameter('odom_frame').value
        self._base_frame = self.get_parameter('base_frame').value
        self._timeout = float(self.get_parameter('cmd_timeout').value)
        self._angles = {
            'up': int(self.get_parameter('s1_up').value),
            'down': int(self.get_parameter('s1_down').value),
        }
        self._repeat = max(1, int(self.get_parameter('repeat').value))
        self._read_signs()
        self.add_on_set_parameters_callback(self._on_param)
        self.get_logger().info(
            'signs: vx %+d  vy %+d  wz %+d  odom %+d' % (
                int(self._sgn_x), int(self._sgn_y), int(self._sgn_w), int(self._sgn_odom)))

        self._link = SerialLink(port, baud, self.get_logger())
        self.get_logger().info(f'chassis link open on {port} at {baud} 8N1')

        self._pub_odom = self.create_publisher(Odometry, self._odom_topic, 20)
        self._pub_state = self.create_publisher(String, '/lift_state', 10)
        self.create_subscription(Twist, self._cmd_topic, self._on_cmd, 10)
        self.create_subscription(String, '/lift_cmd', self._on_lift, 10)

        self._vx = self._vy = self._wz = 0.0
        self._cmd_t = 0.0
        self._last_cmd = 0.0
        self._x = self._y = self._yaw = 0.0
        # Time until which O lines are discarded: the chassis link is
        # noisy for a moment after it opens and one bad sample of wz
        # integrated over 0.2 s is worth tens of degrees of heading.
        self._warm_until = None
        self._last_odom = None
        self._frames = 0
        self._servo = None

        rate = max(5.0, float(self.get_parameter('rate').value))
        self.create_timer(1.0 / rate, self._tick)
        self.create_timer(5.0, self._watchdog)

    # ------------------------------------------------------------------ signs
    def _read_signs(self):
        """Motor polarity differs board to board; keep every axis switchable.

        invert_* flips what we send, invert_odom flips what we report back.
        """
        self._sgn_x = -1.0 if bool(self.get_parameter('invert_vx').value) else 1.0
        self._sgn_y = -1.0 if bool(self.get_parameter('invert_vy').value) else 1.0
        self._sgn_w = -1.0 if bool(self.get_parameter('invert_wz').value) else 1.0
        self._sgn_odom = -1.0 if bool(self.get_parameter('invert_odom').value) else 1.0
        self._read_cal()

    def _read_cal(self):
        self._trim = float(self.get_parameter('straight_trim').value)
        self._cal_v = float(self.get_parameter('odom_scale_v').value)
        self._cal_w = float(self.get_parameter('odom_scale_w').value)

    def _on_param(self, params):
        # the callback runs before the value is committed, so take the new value
        # from the request instead of reading it back off the node
        for p in params:
            if p.name == 'invert_vx':
                self._sgn_x = -1.0 if bool(p.value) else 1.0
            elif p.name == 'invert_vy':
                self._sgn_y = -1.0 if bool(p.value) else 1.0
            elif p.name == 'invert_wz':
                self._sgn_w = -1.0 if bool(p.value) else 1.0
            elif p.name == 'invert_odom':
                self._sgn_odom = -1.0 if bool(p.value) else 1.0
            elif p.name == 'straight_trim':
                self._trim = float(p.value)
            elif p.name == 'odom_scale_v':
                self._cal_v = float(p.value)
            elif p.name == 'odom_scale_w':
                self._cal_w = float(p.value)
        self.get_logger().info(
            'signs now vx %+d vy %+d wz %+d odom %+d; trim %+.4f rad/m, '
            'scale v %.4f w %.4f' % (
                int(self._sgn_x), int(self._sgn_y),
                int(self._sgn_w), int(self._sgn_odom),
                self._trim, self._cal_v, self._cal_w))
        return SetParametersResult(successful=True)

    # ---------------------------------------------------------------- inputs
    def _on_cmd(self, msg):
        tx = self._sgn_x * float(msg.linear.x)
        # chassis convention -> firmware convention (see invert_vy/invert_wz)
        ty = self._sgn_y * float(msg.linear.y)
        tw = self._sgn_w * float(msg.angular.z)
        if self._trim != 0.0 and msg.linear.x != 0.0:
            # The left side runs 1.6 % slower than the right, so a pure-forward
            # demand curves left at 0.0865 rad per metre travelled.  Do the
            # arithmetic in the chassis frame, then convert, or the mirror flags
            # flip the correction along with everything else.
            tw += self._sgn_w * (-self._trim * float(msg.linear.x))

        # The four gear motors do not spin up at the same rate and a mecanum base
        # has nothing to take a yaw kick back with: measured on the bench, one
        # 0.8 s start at 0.15 m/s turned the robot 12 deg and the heading kept
        # walking off over a sequence of short moves.  Ramp the demand instead.
        # Slowing down and stopping pass straight through, so the dead-man stop
        # is still instant.
        now = time.monotonic()
        dt = now - self._cmd_t if self._cmd_t > 0.0 else 0.0
        self._cmd_t = now
        # A long pause must not buy a free jump: cap the interval we integrate
        # over, so coming back from idle still ramps.
        dt = min(dt, 0.1)
        lim_v = float(self.get_parameter('slew_v').value) * dt
        lim_w = float(self.get_parameter('slew_w').value) * dt
        self._vx = self._ramp(self._vx, tx, lim_v)
        self._vy = self._ramp(self._vy, ty, lim_v)
        self._wz = self._ramp(self._wz, tw, lim_w)
        self._last_cmd = self._now()

    @staticmethod
    def _ramp(cur, target, limit):
        """Move towards target by at most limit; never slow the response down."""
        if limit <= 0.0 or abs(target) <= abs(cur) or cur * target < 0.0:
            return target
        step = target - cur
        if step > limit:
            step = limit
        elif step < -limit:
            step = -limit
        return cur + step

    def _on_lift(self, msg):
        word = msg.data.strip().lower()
        if word not in self._angles:
            self.get_logger().warning(f'unknown lift command {msg.data!r}')
            return
        angle = self._angles[word]
        self.get_logger().info(f'lift {word}: S1={angle} deg')
        for _ in range(self._repeat):
            self._link.write_line(f'S {angle}')
        self._pub_state.publish(String(data=word))

    # ------------------------------------------------------------------ loop
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _tick(self):
        now = self._now()
        if now - self._last_cmd > self._timeout:
            self._vx = self._vy = self._wz = 0.0
            self._link.write_line('V 0.0000 0.0000 0.0000')
        else:
            self._link.write_line(
                f'V {self._vx:.4f} {self._vy:.4f} {self._wz:.4f}')
        for line in self._link.read_lines(0.0):
            self._on_line(line, now)

    def _on_line(self, line, now):
        if not line:
            return
        kind = line[0]
        if kind == 'O':
            parts = line.split()
            if len(parts) < 4:
                return
            try:
                vx, vy, wz = (float(v) for v in parts[1:4])
            except ValueError:
                return
            # The chassis echoes back the numbers it was sent, i.e. the same
            # mirrored frame the command went out in.  Undo it per axis, so
            # /odom_raw always carries the sign the caller commanded: +x forward,
            # +y left, +z CCW.  A uniform flip here would also mirror x and send
            # the map (and the game manager's loop) the wrong way down the field.
            if self._warm_until is None:
                self._warm_until = now + 3.0
                self.get_logger().info(
                    'chassis link warmed up: odometry starts at zero 3.0 s from now')
            if now < self._warm_until:
                return
            vx *= self._sgn_x
            vy *= self._sgn_y
            wz *= self._sgn_w
            if self._sgn_odom < 0.0:
                vx, vy, wz = -vx, -vy, -wz
            # Encoder calibration (tools/cal_wheel.py, 2026-11-25).
            # Counts are honest, but counts->metres uses MOTOR_WHEEL_CIRCLE =
            # 204.2 mm and a tape measure says the chassis covers ~2.9 % more
            # ground than the odometry claims, so that constant is short.
            # Neutral by default: set it at launch or with
            #   ros2 param set /serial_base odom_scale_v 1.029
            sv = self._cal_v
            if sv != 1.0:
                vx *= sv
                vy *= sv
            sw = self._cal_w
            if sw != 1.0:
                wz *= sw
            if self._publish_odom_ok:
                self._publish_odom(vx, vy, wz, now)
        elif kind == 'B':
            self.get_logger().info(f'chassis firmware banner: {line[1:].strip()}')
        elif kind == 'L':
            self._servo = line[1:].strip()

    def _publish_odom(self, vx, vy, wz, now):
        # A booting ESP32, or a stalled reader catching up, can hand us one
        # absurd sample.  Integrated over even a tenth of a second that is tens
        # of degrees of heading, and every map-frame route afterwards is wrong
        # (seen 2026-11-25: +56.4 deg of phantom yaw on the START pad).
        # The chassis cannot exceed these speeds, so anything beyond is garbage.
        if abs(vx) > 1.6 or abs(vy) > 1.6 or abs(wz) > 3.5:
            self._odom_rejected = getattr(self, '_odom_rejected', 0) + 1
            if self._odom_rejected % 20 == 1:
                self.get_logger().warn(
                    f'odometry sample rejected #{self._odom_rejected}: '
                    f'vx {vx:+.3f} vy {vy:+.3f} wz {wz:+.3f}')
            self._last_odom = now
            return
        # At rest the encoders still jitter by a count or two; integrating that
        # over a whole session walks the pose away from the pad.
        if abs(wz) < 0.05:
            wz = 0.0
        if abs(vx) < 0.006:
            vx = 0.0
        if abs(vy) < 0.006:
            vy = 0.0
        if self._last_odom is not None:
            dt = max(0.0, min(0.08, now - self._last_odom))
            c, s = math.cos(self._yaw), math.sin(self._yaw)
            self._x += (vx * c - vy * s) * dt
            self._y += (vx * s + vy * c) * dt
            self._yaw = math.atan2(
                math.sin(self._yaw + wz * dt), math.cos(self._yaw + wz * dt))
        self._last_odom = now
        self._frames += 1

        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._odom_frame
        msg.child_frame_id = self._base_frame
        msg.pose.pose.position.x = self._x
        msg.pose.pose.position.y = self._y
        msg.pose.pose.orientation.z = math.sin(self._yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(self._yaw / 2.0)
        msg.twist.twist.linear.x = vx
        msg.twist.twist.linear.y = vy
        msg.twist.twist.angular.z = wz
        msg.pose.covariance[0] = 0.02
        msg.pose.covariance[7] = 0.02
        msg.pose.covariance[35] = 0.05
        msg.twist.covariance[0] = 0.01
        msg.twist.covariance[7] = 0.01
        msg.twist.covariance[35] = 0.02
        self._pub_odom.publish(msg)

    def _watchdog(self):
        if self._frames == 0:
            self.get_logger().warning(
                'no O frames from the chassis: is /dev/esp32 the right port, '
                'and is serial_firmware flashed?')
        else:
            self.get_logger().debug(f'{self._frames} odom frames')


def main(args=None):
    rclpy.init(args=args)
    node = SerialBase()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node._link.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
