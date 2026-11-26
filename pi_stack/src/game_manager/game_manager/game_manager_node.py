#!/usr/bin/env python3
"""Mission state machine for the DASE7503 logistics game.

The whole match is driven by two inputs: QR codes from ``/qr_detected`` and
navigation results from Nav2's ``navigate_to_pose`` action.  The robot never
"sees" the field by itself except through those two channels.

State flow::

    WAIT_START --START--> DRIVE_TO_RACK --arrived--> WAIT_RACK_QR
        --RACKx_xxxx--> DOCK_RACK --under the rack--> LIFT_UP --lifted-->
        DRIVE_TO_DEST (staging pose) --arrived--> DOCK_SLOT --in the slot-->
        LIFT_DOWN --lowered--> EXIT_SLOT --backed out--> next rack ...
        ... after the last rack --> WAIT_END_QR --END--> DONE

DOCK_RACK / DOCK_SLOT / EXIT_SLOT are the "last 40 cm" the Nav2 goal tolerance
cannot do: the robot centres on the rack's QR plate (visual servoing on the
geometry published by qr_scanner on /qr_detection), then drives straight under
the rack along its normal, and later straight into / out of the drop slot.  They
talk to /cmd_vel directly and read the robot pose from TF map -> base_link.
With ``use_docking:=false`` the old behaviour (lift at the approach pose) is kept.

Run without Nav2 (dry run) to test the logic on a desk::

    ros2 run game_manager game_manager --ros-args -p use_nav2:=false

In dry-run mode every "drive" simply takes ``dry_run_travel_time`` seconds,
so QR events can be injected by hand::

    ros2 topic pub --once /qr_detected std_msgs/msg/String \
        "{data: 'START'}"
"""

import json
import itertools
import math

import rclpy
try:
    from game_manager.scan_yaw import ScanYaw
except ImportError:            # running straight from the source tree
    from scan_yaw import ScanYaw
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from sensor_msgs.msg import LaserScan
from rclpy.action import ActionClient
from rclpy.clock import ClockType
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool, Int32, String

from .motion import (CARRY_PAD, Pose2D, line_cmd, plate_in_map, plan_route,
                     rack_centre_from_plate, servo_cmd, strafe_cmd,
                     strafe_line_cmd, strafe_servo, wrap)

try:
    from nav2_msgs.action import NavigateToPose
except ImportError:  # allows dry-run testing on machines without Nav2
    NavigateToPose = None

try:
    from tf2_ros import Buffer, TransformListener
except ImportError:  # dry-run on a machine without tf2
    Buffer = TransformListener = None

WAIT_START = 'WAIT_START'
DRIVE_TO_RACK = 'DRIVE_TO_RACK'
WAIT_RACK_QR = 'WAIT_RACK_QR'
DRIVE_TO_REAR_PAD = 'DRIVE_TO_REAR_PAD'   # go round the rack to its back face
SPIN_REAR = 'SPIN_REAR'                   # turn to the back face for a rear dock
SPIN_BACK = 'SPIN_BACK'                   # turn back to the front face afterwards
DOCK_RACK = 'DOCK_RACK'
LIFT_UP = 'LIFT_UP'
DRIVE_TO_DEST = 'DRIVE_TO_DEST'
DOCK_SLOT = 'DOCK_SLOT'
LIFT_DOWN = 'LIFT_DOWN'
EXIT_SLOT = 'EXIT_SLOT'
BACK_OUT = 'BACK_OUT'      # reversing out from under a rack after a lift fault
WAIT_END_QR = 'WAIT_END_QR'
SPIN_END = 'SPIN_END'
DONE = 'DONE'

RACK_LETTERS = ('A', 'B', 'C', 'D')
POINTS_PER_SHIPMENT = 5


def yaw_to_quaternion(yaw):
    """Return the (x, y, z, w) quaternion for a rotation about z."""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class GameManager(Node):
    """Runs one match: START QR -> 4 racks -> destination -> END QR."""

    def __init__(self):
        super().__init__('game_manager')

        self.declare_parameter('use_nav2', True)
        self.declare_parameter('set_initial_pose', False)
        self.declare_parameter('dry_run_travel_time', 3.0)
        self.declare_parameter('mission_timeout', 180.0)
        # Bench/demo: drive straight to each goal with the heading locked, the way
        # the simulator moves the robot, instead of asking Nav2 for a curve.
        self.declare_parameter('direct_drive', False)
        self.declare_parameter('direct_speed', 0.26)
        # route_script: JSON dumped by tools/dump_sim_route.py.  When set, every
        # navigation leg is taken verbatim from the recording, so the real robot
        # drives exactly the polyline the simulator drew (same lengths, same
        # corners).  Any retry would desynchronise the two, so it is bench-only.
        self.declare_parameter('route_script', '')
        self.declare_parameter('rack_scan_timeout', 15.0)
        self.declare_parameter('end_sweep_after', 14.0)
        self.declare_parameter('pose_reanchor', True)
        # A QR re-anchor may only eat *map drift*, never a mis-placed rack.  On
        # 2026-11-25 rack A sat 0.21 m off its blueprint spot; folding that into the
        # pose dragged the whole map, and with it the destination slots (which are
        # blueprint coordinates), so the rack was dropped at the edge of the zone.
        self.declare_parameter('reanchor_max', 0.080)
        self.declare_parameter('end_scan_timeout', 20.0)
        self.declare_parameter('lift_time', 1.5)
        # /lift_cmd is fire-and-forget; lift_bridge echoes the word on /lift_state.
        # No echo within the timeout means the bridge or the servo link is dead
        # (the servo itself is open loop, so this is the only feedback there is).
        # Set require_lift_ack:=false for bench tests without lift_bridge.
        self.declare_parameter('require_lift_ack', True)
        self.declare_parameter('lift_ack_timeout', 1.0)
        self.declare_parameter('lift_retries', 2)
        # Nav2 goal rejections / timeouts to ride out per leg before giving up
        # on that rack (one retry used to be enough; two more cost a few seconds
        # each and the nominal run has ~30 s of margin).
        self.declare_parameter('nav_retries', 2)
        self.declare_parameter('rack_order', 'D,B,A,C')
        self.declare_parameter('require_end_qr', True)

        # The END plate sits at the destination point, so the camera sees it
        # on every delivery.  Treating a mid-mission END as "stop" would end
        # the match after the first rack, so it is ignored unless asked for.
        self.declare_parameter('end_qr_stops_mission', False)
        # Only accept the QR of the rack we drove to.  A plate from the
        # neighbouring rack can enter the frame at the approach pose.
        self.declare_parameter('strict_rack_match', True)
        # A rack QR first seen on the way in stays valid this long, so the
        # robot does not have to re-read a plate it is already parked under.
        self.declare_parameter('rack_qr_cache_time', 30.0)

        self.declare_parameter('start_x', 2.6)
        self.declare_parameter('start_y', 0.4)
        self.declare_parameter('start_yaw', 0.0)
        self.declare_parameter('destination_x', 0.15)
        self.declare_parameter('destination_y', 1.0)
        self.declare_parameter('destination_yaw', 3.1416)
        for letter in RACK_LETTERS:
            key = letter.lower()
            self.declare_parameter(f'rack_{key}_x', 0.8)
            self.declare_parameter(f'rack_{key}_y', 1.6)
            self.declare_parameter(f'rack_{key}_yaw', 0.0)
            # Optional staging pose for racks that share a corridor narrower than
            # the chassis (A sits 1.4 cm from rack D's near legs).  When via_x is
            # non-zero the robot drives there first and only then slides into the
            # pad, instead of dragging its tail through D on the way in.
            self.declare_parameter(f'rack_{key}_via_x', 0.0)
            # Rack D needs two hops: the START plate stands between it
            # and everything north of it, so one corner is not enough.
            self.declare_parameter(f'rack_{key}_via2_x', 0.0)
            self.declare_parameter(f'rack_{key}_via_y', 0.0)
            self.declare_parameter(f'rack_{key}_via_yaw', 0.0)

        # Optional per-delivery drop points inside the destination zone,
        # "x,y,yaw;x,y,yaw;...".  Each delivery uses the next one, so the
        # robot does not drive into the rack it dropped last time.
        self.declare_parameter('destination_points', '')

        # ---- docking: the last 40 cm into / out of a rack or a drop slot ----
        self.declare_parameter('use_docking', True)
        self.declare_parameter('rack_front_yaw', 0.0)      # QR face direction
        self.declare_parameter('plate_to_center', 0.074)   # QR plate -> rack centre
        # How far the code is clipped off the rack's centre line (along the front
        # face).  Measured on the real racks: the blue bracket is not centred.
        self.declare_parameter('qr_offset_y', 0.0)
        self.declare_parameter('camera_forward', 0.1086)   # camera optical centre x on base_link
        self.declare_parameter('stop_range', 0.30)         # servo stop distance
        self.declare_parameter('lift_offset', 0.0)         # lift centre ahead of base_link
        self.declare_parameter('stage_distance', 0.35)
        # Standing START / END posts: the planner treats them as obstacles.
        self.declare_parameter('start_qr_x', 2.46)
        self.declare_parameter('start_qr_y', 1.36)
        self.declare_parameter('end_qr_x', 0.76)
        self.declare_parameter('end_qr_y', 1.66)
        # WAIT_RACK_QR slides the chassis +-rack_scan_strafe across the approach
        # pose.  Next to rack D that swing stopped 3 mm from the START post, so
        # the strafe target is clamped to keep the body box this far off a post.
        self.declare_parameter('post_clearance', 0.030)
        # Rear docking: both faces of a rack carry the same QR plate.  If the front
        # face is not readable the robot slides to a pre-computed pad BEHIND the rack,
        # spins 180 deg there (the only rotation in the mission) and docks backwards.
        # Rear pads are generated per rack; declare them so the YAML overrides apply.
        for _k in RACK_LETTERS:
            # The printed holder clips into a slot on the top board, and that slot is
            # not in the same place on every rack -> per-rack offset that overrides the
            # global qr_offset_y (0.0 = fall back to the global value).
            self.declare_parameter(f'rack_{_k.lower()}_qr_offset_y', 0.0)
            self.declare_parameter(f'rack_{_k.lower()}_rear_x', 0.0)
            self.declare_parameter(f'rack_{_k.lower()}_rear_y', 0.0)
            self.declare_parameter(f'rack_{_k.lower()}_rear_yaw', 0.0)
            # Docking from the back is usually slower (back out + two spins), so
            # it is only a fallback; a rack can be switched to "back first" here
            # when its front approach is the long way round.
            self.declare_parameter(f'rack_{_k.lower()}_prefer_back', False)
        self.declare_parameter('rear_dock_enabled', True)
        self.declare_parameter('spin_w', 0.9)
        self.declare_parameter('start_scan_w', 0.35)
        self.declare_parameter('drive_yaw', 3.1416)
        self.declare_parameter('hold_w', 0.20)
        self.declare_parameter('hold_k', 2.5)
        self.declare_parameter('spin_tol', 0.05)
        self.declare_parameter('dock_timeout', 25.0)
        # rack docking stands still, hunts the plate by turning, servos, then
        # pushes ~0.55 m; 25 s was not enough and killed every push halfway
        self.declare_parameter('rack_dock_timeout', 48.0)
        # Field builds with no working camera: map->odom is already pinned on
        # the START pad at drive_yaw, so the plate sweep has nothing to add.
        self.declare_parameter('assume_at_start', False)
        self.declare_parameter('servo_acquire_timeout', 2.5)
        # Blind-band escape: camera at 0.132 m looking level, plate at ~0.232 m, so the
        # plate leaves the top of the frame from closer than ~0.27 m.  Back off once.
        self.declare_parameter('dock_backoff_speed', 0.08)   # reverse speed [m/s]
        self.declare_parameter('dock_backoff_time', 1.4)     # 0.11 m at 0.08 m/s
        # racks whose lane is too narrow to strafe in during the dock (A: D is 0.803 m away)
        self.declare_parameter('narrow_lane_racks', '')
        # The rear pad sits 0.29 m from the back plate; with a level camera
        # the plate is then 19 deg above the optical axis, outside the
        # 13.7 deg half field.  2.5 s at 0.08 m/s pulls back 0.20 m so the
        # plate comes back into frame.
        self.declare_parameter('rear_backoff_time', 2.5)
        # C sits 0.20 m from the wall: a 180 deg spin there swings the chassis
        # corners (0.150 m) through the wall, so the turn is made at a standoff
        # point and the last 0.13 m is a sideways slide onto the pad.
        self.declare_parameter('rear_spin_clear', 0.23)      # keep this far from a wall
        self.declare_parameter('field_y', 2.00)
        self.declare_parameter('dock_backoff_after', 0.8)    # wait, then back off
        self.declare_parameter('v_servo', 0.08)
        self.declare_parameter('v_line', 0.10)
        self.declare_parameter('v_exit', 0.12)
        self.declare_parameter('dry_run_dock_time', 1.5)
        # While waiting for END, turn in place to look for the plate.
        self.declare_parameter('end_scan_spin_w', 0.0)
        # The END plate hangs at the far end of the field; after the last drop the robot
        # strafes to a point in front of it (no rotation at all) and waits there.
        self.declare_parameter('end_scan_standoff', 0.50)
        self.declare_parameter('end_scan_use_pose', True)
        # The END plate is not at the destination centre on the real field (it sits in
        # the lower-left corner of the zone), so the stand-off pose has to be given
        # explicitly instead of being derived from destination_x/y.
        self.declare_parameter('end_pad_x', 0.0)
        self.declare_parameter('end_pad_y', 0.0)
        self.declare_parameter('end_pad_yaw', 3.1416)
        # At the approach pose the rack's plate may sit just outside the camera's
        # field of view (Nav2 stops within 10 cm / 11 deg of the goal, the rack
        # position is only known to a few cm): after `delay` s without the QR,
        # sweep left / right by about +-0.5 rad until it shows up.
        self.declare_parameter('rack_scan_sweep_w', 0.0)
        # Rotation-free search: a mecanum base slides +-`rack_scan_strafe` m across the
        # approach pose instead of panning the camera.  At 0.5 m the plate moves 18 deg.
        self.declare_parameter('rack_scan_strafe', 0.16)
        # Stand still at the rack.  The plate is a 38.6 mm square and the camera's
        # half field of view is 31 deg, so any sway throws it out of frame -- and
        # every strafe moved the body into the gap between the rack legs.  So:
        # stand, turn a little, stand again.  No strafe, no reverse, no rear pad.
        self.declare_parameter('rack_hold', 2.5)          # seconds of silence on arrival
        self.declare_parameter('rack_turn_step', 15.0)    # degrees per search step
        self.declare_parameter('rack_turn_amp', 32.0)     # degrees each way
        self.declare_parameter('rack_turn_rate', 0.16)    # rad/s, slow on purpose
        self.declare_parameter('rack_turn_settle', 0.9)   # seconds held still per step
        self.declare_parameter('rack_qr_far', 1.00)       # metres a plate may be and count
        self.declare_parameter('rack_scan_sweep_delay', 1.0)
        self.declare_parameter('rack_scan_sweep_period', 1.5)
        for letter in RACK_LETTERS:
            key = letter.lower()
            self.declare_parameter(f'rack_{key}_cx', 0.0)  # nominal centre
            self.declare_parameter(f'rack_{key}_cy', 0.0)

        self._use_nav2 = bool(self.get_parameter('use_nav2').value)
        self._set_initial_pose = bool(
            self.get_parameter('set_initial_pose').value)
        self._dry_run_time = float(
            self.get_parameter('dry_run_travel_time').value)
        self._mission_timeout = float(
            self.get_parameter('mission_timeout').value)
        self._rack_scan_timeout = float(
            self.get_parameter('rack_scan_timeout').value)
        self._end_scan_timeout = float(
            self.get_parameter('end_scan_timeout').value)
        self._lift_time = float(self.get_parameter('lift_time').value)
        self._require_lift_ack = bool(
            self.get_parameter('require_lift_ack').value)
        self._lift_ack_timeout = float(
            self.get_parameter('lift_ack_timeout').value)
        self._lift_retries = int(self.get_parameter('lift_retries').value)
        self._nav_retries = int(self.get_parameter('nav_retries').value)
        self._require_end_qr = bool(
            self.get_parameter('require_end_qr').value)
        self._end_qr_stops_mission = bool(
            self.get_parameter('end_qr_stops_mission').value)
        self._strict_rack_match = bool(
            self.get_parameter('strict_rack_match').value)
        self._rack_qr_cache_time = float(
            self.get_parameter('rack_qr_cache_time').value)
        self._destination_points = self._parse_destination_points(
            str(self.get_parameter('destination_points').value))
        self._use_docking = bool(self.get_parameter('use_docking').value)
        self._front_yaw = self._param('rack_front_yaw')
        self._face_yaw = self._front_yaw     # face being docked to (flips at the back)
        self._spin_back_at_pad = False      # SPIN_BACK: reached the pad, may turn
        self._rear_enabled = self._param('rear_dock_enabled')
        # When a rack is lifted from its back face the base points +x.  Keeping that
        # heading all the way to the slot (reversing in) saves a 180 deg spin per
        # rack; None means "drop the usual way round" (nose towards -x).
        self._drop_yaw = None
        # Parking too close on the rear face pushes the plate past the top of the
        # frame: back off once, re-align, then keep waiting.
        self._rear_backoff_done = False
        self._rear_backoff_until = None
        self._spin_w = self._param('spin_w')
        self._spin_tol = self._param('spin_tol')
        self._rear_tried = set()
        self._search_dock_tried = False
        # Running map-frame correction, re-anchored on every rack whose plate is
        # read.  Wheel odometry alone is 2-3 % short, which is 0.25 m by rack C.
        self._pose_fix = [0.0, 0.0]
        self._rear_leg2 = None
        self._rear_spin_done = False
        self._spin_target = None
        self._start_sweep_at = None
        self._scan_w = self._param('start_scan_w')
        self._drive_yaw = self._param('drive_yaw')
        self._hold_w = abs(self._param('hold_w'))
        self._hold_k = self._param('hold_k')
        self._start_seen = False
        self._start_qr = (self._param('start_qr_x'), self._param('start_qr_y'))
        # Racks whose approach lane is too narrow to strafe in (A sits 0.803 m from D).
        self._narrow = set(x.strip().upper() for x in
                            str(self.get_parameter('narrow_lane_racks').value).split(',')
                            if x.strip())
        self._plate_to_center = self._param('plate_to_center')
        self._qr_offset_y = self._param('qr_offset_y')
        self._camera_forward = self._param('camera_forward')
        self._stop_range = self._param('stop_range')
        self._lift_offset = self._param('lift_offset')
        self._stage_distance = self._param('stage_distance')
        self._dock_timeout = self._param('dock_timeout')
        self._assume_at_start = bool(self._param('assume_at_start'))
        self._servo_acquire_timeout = self._param('servo_acquire_timeout')
        self._backoff_speed = self._param('dock_backoff_speed')
        self._backoff_time = self._param('dock_backoff_time')
        self._backoff_after = self._param('dock_backoff_after')
        self._v_servo = self._param('v_servo')
        self._v_line = self._param('v_line')
        self._v_exit = self._param('v_exit')
        self._dry_run_dock_time = self._param('dry_run_dock_time')
        self._end_spin_w = self._param('end_scan_spin_w')
        self._end_standoff = self._param('end_scan_standoff')
        _ex = float(self._param('end_pad_x') or 0.0)
        _ey = float(self._param('end_pad_y') or 0.0)
        self._end_pad = (_ex, _ey, float(self._param('end_pad_yaw'))) if (
            _ex or _ey) else None
        self._end_use_pose = self._param('end_scan_use_pose')
        self._sweep_w = self._param('rack_scan_sweep_w')
        self._sweep_delay = self._param('rack_scan_sweep_delay')
        self._sweep_period = self._param('rack_scan_sweep_period')
        self._scan_strafe = self._param('rack_scan_strafe')
        self._wait_pose = None
        self._state_t0 = 0.0

        order = str(self.get_parameter('rack_order').value)
        self._rack_order = [letter.strip().upper()
                            for letter in order.split(',')
                            if letter.strip().upper() in RACK_LETTERS]

        self._state = WAIT_START
        self._state_pub = self.create_publisher(String, '/game_state', 10)
        self._score_pub = self.create_publisher(Int32, '/game_score', 10)
        self._lift_pub = self.create_publisher(String, '/lift_cmd', 10)
        # lift_bridge echoes every command here; the mission result goes out too
        # so the supervisor can print why it stopped.
        self._result_pub = self.create_publisher(String, '/mission_result', 10)
        self._lift_ack = None
        self._lift_tries = 0
        self._lift_sent_at = 0.0
        self._initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)

        self._cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self._qr_fast_pub = self.create_publisher(Bool, '/qr_fast_mode', 10)

        self.create_subscription(
            String, '/lift_state', self._on_lift_state, 10)
        self.create_subscription(
            String, '/qr_detected', self._on_qr, 10)
        # Geometry of every decoded QR (JSON: text, fwd, left, bearing, stamp).
        self.create_subscription(
            String, '/qr_detection', self._on_qr_detection, 10)
        self._detections = {}     # text -> latest detection dict
        self._geometry_seen = False   # has qr_scanner ever published /qr_detection?
        # Turning on the spot is the one place the wheels lie. On the padded
        # floor the rollers slip and the encoders report a turn the body never
        # made (measured: 58 deg reported for 61 deg of real turn in one run,
        # 84 deg for 68 deg in the next), so the search spin is counted with
        # the scan instead: geometry cannot slip.
        self._spin_yaw = ScanYaw()
        self._spin_want = None
        self._end_swept = False
        self._spin_yaw_t = None
        self.create_subscription(
            LaserScan, '/scan', self._on_scan_yaw, 10)
        self._tf_buffer = None
        # The buffer is needed in dry run too: with --bench the base is faked by
        # fake_base (odom -> base_link) plus a static map -> odom, so the pose is
        # real enough to drive along the planned route.  Without it every "drive"
        # just waits dry_run_travel_time and the wheels never turn.
        if Buffer is not None:
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self)

        self._nav_client = None
        if self._use_nav2:
            if NavigateToPose is None:
                self.get_logger().error(
                    'nav2_msgs is not installed; falling back to dry run')
                self._use_nav2 = False
            else:
                self._nav_client = ActionClient(
                    self, NavigateToPose, 'navigate_to_pose')

        self._mailbox = []       # pending QR payloads, drained in _tick
        self._mission_start = None
        self._deadline = None
        self._arrive_at = None
        self._queue = []
        self._current_rack = None
        self._delivered = []
        self._slots_used = set()   # drop slots already taken (1-based index - 1)
        self._slot_index = None    # slot chosen for the rack being carried
        self._goal_handle = None
        self._dest_attempts = 0
        self._rack_attempts = 0
        self._rack_backed_off = False
        self._rack_via_pending = False
        self._rack_via2_pending = False
        self._rack_qr_cache = {}  # letter -> (payload, clock ns)
        self._dock = None         # active docking motion (dict) or None
        self._delivery_counts = True
        self._fast_ticks = 0
        self._goal_rejects = 0
        self._retry_goal_at = None
        self._direct = bool(self.get_parameter('direct_drive').value)
        self._script = []
        self._script_i = 0
        script = self.get_parameter('route_script').value or ''
        if script:
            try:
                with open(script, encoding='utf-8') as fh:
                    self._script = json.load(fh).get('legs', [])
                self.get_logger().info('route script: %d legs from %s'
                                       % (len(self._script), script))
            except OSError as exc:
                self.get_logger().warn('route script %s: %s' % (script, exc))
        self._direct_speed = float(self.get_parameter('direct_speed').value)
        self._route = []
        self._route_i = 0
        self._route_yaw = None
        self._slot_plan = {}
        self._route_goal = None

        self._set_state(WAIT_START)
        self._publish_score()
        self.create_timer(0.1, self._on_tick)
        self.create_timer(0.05, self._on_motion_tick)

        mode = 'Nav2' if self._use_nav2 else 'DRY RUN (no Nav2)'
        self.get_logger().info(f'game_manager ready in {mode} mode; '
                               f'waiting for START QR')

    # ------------------------------------------------------------------ QR

    def _on_qr(self, msg):
        # Decode happens in another node; queue here so the state machine
        # changes in one place (the timer) instead of inside a callback.
        self.get_logger().info(f'qr in: {msg.data!r} (state {self._state})')
        self._mailbox.append(msg.data.strip())
        if len(self._mailbox) > 20:
            del self._mailbox[:-20]

    def _on_scan_yaw(self, msg):
        """Feed the scan to the spin tracker.

        Kept separate from every other use of /scan: this node does not
        navigate with the lidar, it only counts how far the body really
        turned while searching for a plate.
        """
        try:
            guess = 0.0
            if self._spin_yaw.frames:
                guess = self._spin_yaw.last_step
            self._spin_yaw.feed(msg, guess=guess)
            self._spin_yaw_t = self.get_clock().now()
        except Exception as exc:                       # never kill the mission
            self.get_logger().warn(f'spin tracker failed: {exc}')

    def _on_qr_detection(self, msg):
        try:
            det = json.loads(msg.data)
        except ValueError:
            return
        det['rx_ns'] = self.get_clock().now().nanoseconds
        self._geometry_seen = True
        self._detections[det.get('text', '')] = det

    def _latest_detection(self, prefix, max_age=0.5):
        now = self.get_clock().now().nanoseconds
        best = None
        for text, det in self._detections.items():
            if text.startswith(prefix) and (now - det['rx_ns']) / 1e9 <= max_age:
                if best is None or det['rx_ns'] > best['rx_ns']:
                    best = det
        return best

    def _drain_mailbox(self):
        while self._mailbox:
            text = self._mailbox.pop(0)
            self._handle_qr(text)

    def _handle_qr(self, text):
        if not text:
            return
        if text == 'START':
            if self._state == WAIT_START:
                # Do not start driving from a swept heading: stop the sweep, let
                # WAIT_START swing the body back to drive_yaw, then begin.
                if not self._start_seen:
                    self.get_logger().info('START QR in view; squaring the body up')
                self._start_seen = True
                self._cmd(0.0, 0.0)
            else:
                self.get_logger().info('START QR ignored (mission already on)')
        elif text == 'END':
            if self._state == WAIT_END_QR:
                self._finish('END QR scanned')
            elif self._state == DONE:
                pass
            elif self._state == WAIT_START:
                self.get_logger().info('END QR ignored (mission not started)')
            elif self._end_qr_stops_mission:
                # Opt-in emergency stop; never on for the real field.
                self.get_logger().warning('END QR seen mid-mission, finishing')
                self._finish('END QR scanned early')
            else:
                # The END plate is at the destination, so it is in view on
                # every delivery.  It must not end the match early.
                self.get_logger().info(
                    f'END QR seen while {self._state}, ignored')
        elif text.startswith('RACK'):
            self._handle_rack_qr(text)
        else:
            self.get_logger().warn(f'unknown QR payload: {text!r}')

    def _handle_rack_qr(self, text):
        # RACKA_4X6M -> letter 'A'
        letter = text[4:5].upper() if len(text) > 4 else ''
        if letter not in RACK_LETTERS:
            self.get_logger().warn(f'not a rack QR: {text!r}')
            return

        # Keep every rack tag we see.  The camera usually reads the plate
        # while the robot is still driving towards the rack, before the
        # state machine is waiting for it; the cached copy is reused on
        # arrival so a plate that is now out of view is not lost.
        self._rack_qr_cache[letter] = (
            text, self.get_clock().now().nanoseconds)

        if self._state != WAIT_RACK_QR:
            self.get_logger().debug(f'{text} seen while {self._state}, cached')
            return
        if self._current_rack and letter != self._current_rack:
            if self._strict_rack_match:
                self.get_logger().warning(
                    f'at rack {self._current_rack} but scanned {letter}; '
                    f'ignoring it')
                return
            self.get_logger().warn(
                f'expected rack {self._current_rack} but scanned '
                f'{letter}; using the scanned one for delivery record')
            self._current_rack = letter
        self.get_logger().info(f'rack QR confirmed: {text}')
        if self._use_docking:
            self._start_dock_rack()
        else:
            self._lift_up()

    # --------------------------------------------------------------- states

    def _set_state(self, state):
        self._state = state
        self._state_t0 = self.get_clock().now().nanoseconds / 1e9
        self._state_pub.publish(String(data=state))
        self.get_logger().info(f'state -> {state}')

    def _begin_mission(self):
        self._mission_start = self.get_clock().now()
        self._delivered = []
        self._slots_used.clear()
        self._plan_slots()
        self._slot_index = None
        self._queue = list(self._rack_order)
        self._dest_attempts = 0
        self._goal_rejects = 0
        self._retry_goal_at = None
        self._rack_qr_cache.clear()
        self._rear_tried.clear()
        self._face_yaw = self._front_yaw
        self._publish_score()
        self.get_logger().info(
            f'START scanned; {len(self._queue)} racks queued: '
            f'{", ".join(self._queue)}')
        if self._set_initial_pose:
            self._publish_initial_pose()
        self._next_rack()

    def _next_rack(self):
        self._drop_yaw = None
        self._rear_backoff_done = False
        self._rear_backoff_until = None
        if self._mission_timed_out():
            self._finish('mission timeout')
            return
        if not self._queue:
            if self._require_end_qr:
                self._set_state(WAIT_END_QR)
                self._deadline = self._now_plus(self._end_scan_timeout)
                self.get_logger().info(
                    'all racks delivered; waiting for END QR')
            else:
                self._finish('all racks delivered')
            return
        self._cmd(0.0, 0.0)
        self._current_rack = self._queue.pop(0)
        self._slot_index = None
        self._rack_attempts = 0
        self._face_yaw = self._front_yaw
        self._dock = None
        self._delivery_counts = True
        self._qr_fast(True)          # read the plate early, at the faster decode rate
        key = self._current_rack.lower()
        if self._param(f'rack_{key}_prefer_back') and self._go_round_back():
            # This rack is taken from the back on purpose: skip the front approach
            # pose entirely, the pad is usually much closer to the drop zone.
            return
        self._set_state(DRIVE_TO_RACK)
        via_x = self._param(f'rack_{key}_via_x')
        self._rack_via_pending = via_x != 0.0
        self._rack_via2_pending = self._param(f'rack_{key}_via2_x') != 0.0
        if self._rack_via_pending:
            # Rack A shares its corridor with D: reach the staging pose north of
            # the aisle first, then slide in sideways.  Straight from START the
            # 18.9 cm body drags through D's near legs (measured 4-7 mm).
            self.get_logger().info(
                f'staging at ({via_x:.2f}, {self._param(f"rack_{key}_via_y"):.2f}) '
                f'before rack {self._current_rack}')
            self._drive_to(
                via_x,
                self._param(f'rack_{key}_via_y'),
                self._param(f'rack_{key}_via_yaw'))
        else:
            self._drive_to(
                self._param(f'rack_{key}_x'),
                self._param(f'rack_{key}_y'),
                self._param(f'rack_{key}_yaw'),
            )

    def _lift_up(self):
        self._dock = None
        self._qr_fast(False)
        self._set_state(LIFT_UP)
        self._lift_tries = 0
        self._lift_send('up')
        self._deadline = self._now_plus(self._lift_time)
        self.get_logger().info(
            f'lift up for rack {self._current_rack}')

    def _lift_send(self, word):
        self._lift_ack = None
        self._lift_tries += 1
        self._lift_sent_at = self._secs()
        self._lift_pub.publish(String(data=word))

    def _on_lift_state(self, msg):
        word = (msg.data or '').strip().lower()
        if word:
            self._lift_ack = word

    def _lift_ack_ok(self, now):
        """True once lift_bridge echoed the command; resend, then give up."""
        if not self._require_lift_ack:
            return True
        if self._lift_ack is not None:
            return True
        waited = self._secs() - self._lift_sent_at
        if waited < self._lift_ack_timeout:
            return False
        if self._lift_tries <= self._lift_retries:
            self.get_logger().warn(
                f'no lift acknowledgement after {waited:.1f} s; resending '
                f'({self._lift_tries}/{self._lift_retries + 1})')
            self._lift_send('up' if self._state == LIFT_UP else 'down')
            return False
        if self._state == LIFT_UP:
            self.get_logger().error(
                'lift_bridge never acknowledged "up": the bridge is not '
                f'running or the servo link is dead - backing out and aborting '
                f'(rack {self._current_rack} stays on the floor)')
            self._back_out()
        else:
            # Nothing better to do: the rack is already in the slot.  Say so
            # loudly instead of reporting a clean run.
            self.get_logger().error(
                'lift_bridge never acknowledged "down"; the rack may still be '
                'lifted - check servo_s1 before the next run')
            self._delivery_counts = False
            self._lift_ack = 'timeout'      # let the normal path continue
        return self._lift_ack is not None

    def _back_out(self):
        """Reverse out of the rack before stopping: we are under it right now."""
        if not (self._use_nav2 and self._use_docking) or self._v_exit <= 0.0:
            self._finish('lift not acknowledged')
            return
        self._set_state(BACK_OUT)
        travel = max(self._plate_to_center, self._stage_distance * 0.5)
        self._back_out_until = self._now_plus(travel / self._v_exit)
        self._cmd(-self._v_exit, 0.0)

    def _drive_to_destination(self):
        if self._destination_points and self._slot_index is None:
            self._slot_index = self._choose_slot()
            if self._slot_index is not None:
                self._slots_used.add(self._slot_index)
                x, y, _yaw = self._destination_points[self._slot_index]
                self.get_logger().info(
                    f'drop slot {self._slot_index + 1} at ({x:.2f}, {y:.2f})')
        self._set_state(DRIVE_TO_DEST)
        if self._use_docking:
            self._drive_to(*self._staging_pose())
        else:
            self._drive_to(*self._destination_pose())

    def _lift_down(self):
        self._set_state(LIFT_DOWN)
        self._lift_tries = 0
        self._lift_send('down')
        self._deadline = self._now_plus(self._lift_time)

    def _delivery_done(self):
        self._dock = None
        if (self._delivery_counts and self._current_rack
                and self._current_rack not in self._delivered):
            self._delivered.append(self._current_rack)
            self.get_logger().info(
                f'shipment delivered ({len(self._delivered)} total, '
                f'score {len(self._delivered) * POINTS_PER_SHIPMENT})')
        elif not self._delivery_counts:
            self.get_logger().warn(
                f'rack {self._current_rack} was NOT delivered; moving on')
        self._publish_score()
        self._current_rack = None
        self._dest_attempts = 0
        self._next_rack()

    def _hand_over(self):
        """Stop Nav2 before driving the chassis by hand.

        From DOCK_* on, the node publishes its own /cmd_vel (strafe under the plate).  A
        goal that is still active keeps commanding the base at the same time -- two
        publishers fighting over one chassis, which is exactly how a dock ends up 30 deg
        off and puts a corner into a rack leg.
        """
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
            self._goal_handle = None

    def _finish(self, reason):
        if self._state == DONE:
            return
        self._dock = None
        self._cmd(0.0, 0.0)
        self._qr_fast(False)
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
            self._goal_handle = None
        self._lift_pub.publish(String(data='down'))
        self._result_pub.publish(String(data=reason))
        self._set_state(DONE)
        self.get_logger().info(
            f'mission finished: {reason}; '
            f'{len(self._delivered)} shipments, '
            f'score {len(self._delivered) * POINTS_PER_SHIPMENT}')

    # -------------------------------------------------------------- driving

    def _drive_to(self, x, y, yaw):
        if self._state == DRIVE_TO_RACK:
            self._dest_attempts = 0
        self.get_logger().info(
            f'driving to ({x:.2f}, {y:.2f}, {yaw:.2f})')
        if self._direct:
            self._start_route(x, y, yaw)
            return
        if not self._use_nav2:
            self._arrive_at = self._now_plus(self._dry_run_time)
            return
        if not self._nav_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error(
                'navigate_to_pose server not available; aborting drive')
            self._on_arrival_failed()
            return
        self._last_goal = (x, y, yaw)
        goal = NavigateToPose.Goal()
        goal.pose = self._pose(x, y, yaw)
        self._nav_client.send_goal_async(goal).add_done_callback(
            self._on_goal_response)

    def _racks_for_route(self, keep_target=False):
        """Standing racks plus every rack already parked in the destination zone.

        A rack that has been delivered is no longer at its nominal centre, so the
        slot it went into takes its place in the obstacle list.

        ``keep_target`` puts the rack we are driving towards back into the list.
        It has to be there: the straight run to its approach pose can cut a
        corner of the rack itself (A -> B passes 0.274 m from B's centre where
        0.339 m is needed), and the planner is the only thing that knows it."""
        out = {}
        for letter, (cx, cy) in self._nominal_racks().items():
            if letter in self._delivered:
                continue
            if letter == self._current_rack and not keep_target:
                continue
            out[letter] = (cx, cy)
        points = self._destination_points or ()
        for i in sorted(self._slots_used):
            if i < len(points):
                out[f'parked{i}'] = (points[i][0], points[i][1])
        return out

    def _nominal_racks(self):
        out = {}
        for letter in self._rack_order:
            key = letter.lower()
            cx = self._param(f'rack_{key}_cx')
            cy = self._param(f'rack_{key}_cy')
            if cx is not None and cy is not None:
                out[letter] = (float(cx), float(cy))
        return out

    def _start_route(self, x, y, yaw):
        self._route_yaw = yaw
        pose = self._get_pose()
        if pose is None:
            self._arrive_at = self._now_plus(self._dry_run_time)
            return
        # After LIFT_UP the rack rides on the plate: it sweeps 0.35 m across and
        # 0.14 m along, centred 0.074 m ahead of base_link.  It has to be planned
        # for exactly like the chassis, otherwise the plate clips the next rack.
        # When a rack is on the plate the thing that can hit the next rack is the
        # load, not the chassis: 0.35 m across, centred 0.074 m ahead.  So the whole
        # plan is done in the *load* frame -- start and goal shifted forward by that
        # offset, mover box = the rack itself -- and shifted back before driving.
        # That is exactly how the simulator plans it, which is why the polylines
        # coming out of the two now match.
        carrying = self._state in (LIFT_UP, DRIVE_TO_DEST, DOCK_SLOT, LIFT_DOWN)
        if carrying and self._current_rack is not None:
            c, s_ = math.cos(pose.yaw), math.sin(pose.yaw)
            ox, oy = self._plate_to_center * c, self._plate_to_center * s_
            hx, hy = 0.07, 0.175
        else:
            ox = oy = 0.0
            hx, hy = 0.1245, 0.1045
        # The START and END plates are standing posts on the field, not paint: a leg
        # that clips them is a real crash.  Plan around them like any other box.
        extra = tuple(
            # The posts are 120 x 120 mm square: 0.060 is their true half size,
            # plus a 50 mm safety ring so a 3 % odometry drift still clears them.
            (self._param(f'{name}_x'), self._param(f'{name}_y'), 0.110, 0.110)
            for name in ('start_qr', 'end_qr')
            if self._param(f'{name}_x') is not None)

        def plan(fx, fy, tx, ty):
            pts = plan_route(fx + ox, fy + oy, tx + ox, ty + oy,
                             self._racks_for_route(keep_target=not carrying),
                             hx, hy, extra=extra,
                             pad=CARRY_PAD if carrying else 0.06,
                             on_fallback=lambda *a: self.get_logger().warn(
                                 'no collision-free route to (%.2f, %.2f); '
                                 'driving a straight line' % (tx, ty)))
            pts = [(px - ox, py - oy) for px, py in pts]
            pts[0] = (fx, fy)
            pts[-1] = (tx, ty)
            return pts
        if self._script and self._script_i < len(self._script):
            leg = self._script[self._script_i]
            self._script_i += 1
            sim = [(p[0], p[1]) for p in leg['route']]
            # The script was recorded in the simulator, where each leg starts
            # exactly where the previous one ended.  On the bench the robot
            # stops a few centimetres off, so jumping straight to the second
            # scripted point cuts corners through racks.  Plan a short, safe
            # connector from where we actually are to the scripted start.
            lead = plan(pose.x, pose.y, sim[0][0], sim[0][1])
            pts = lead + sim[1:]
            if len(lead) > 2:
                self.get_logger().info(
                    f'scripted leg {self._script_i}/{len(self._script)}: '
                    f'joining the recorded route from (%.2f, %.2f)' % (pose.x, pose.y))
            self._route = pts
            self._route_i = 1
            self._route_goal = (x, y, yaw)
            length = sum(math.hypot(pts[i + 1][0] - pts[i][0],
                                    pts[i + 1][1] - pts[i][1])
                         for i in range(len(pts) - 1))
            self.get_logger().info(
                f'scripted leg {self._script_i}/{len(self._script)}: '
                f'{len(pts) - 1} legs, {length:.2f} m')
            return
        route = plan(pose.x, pose.y, x, y)
        self._route = route
        self._route_i = 1
        self._route_goal = (x, y, yaw)
        self.get_logger().info(
            f'direct drive: {len(route) - 1} legs, {sum(((route[i+1][0]-route[i][0])**2 + (route[i+1][1]-route[i][1])**2) ** 0.5 for i in range(len(route)-1)):.2f} m')

    def _follow_route(self):
        pose = self._get_pose()
        if pose is None or not self._route:
            return
        if self._route_i >= len(self._route):
            self._cmd(0.0, 0.0)
            self._route = []
            self._on_arrival()
            return
        tx, ty = self._route[self._route_i]
        # Translate only.  A loaded rack stands on the forks; any yaw rate swings it
        # and can drop it, so the chassis keeps one heading for the whole mission and
        # the mecanum wheels do the steering.  The small correction below only holds
        # that heading against drift -- it never turns the robot to a new course.
        heading = self._drive_yaw
        err = wrap(heading - pose.yaw)
        w = max(-self._hold_w, min(self._hold_w, self._hold_k * err))
        vx, vy, done = strafe_cmd(pose, (tx, ty), heading,
                                  v_max=self._direct_speed, k=3.0, tol=0.020)
        if abs(err) > 0.5:
            # Drifted a long way off: stop sliding and let the hold bring it back.
            vx, vy = 0.0, 0.0
        if done:
            self._route_i += 1
            if self._route_i >= len(self._route):
                self._route = []
                self._cmd(0.0, 0.0)
                self._on_arrival()
            return
        self._cmd(vx, w, vy)

    def _pose(self, x, y, yaw):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.position.z = 0.0
        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        return msg

    def _publish_initial_pose(self):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose = self._pose(
            self._param('start_x'),
            self._param('start_y'),
            self._param('start_yaw')).pose
        for i in range(6):
            msg.pose.covariance[i * 7] = 0.25 if i < 3 else 0.07
        self._initial_pose_pub.publish(msg)
        self.get_logger().info('initial pose published')

    def _on_goal_response(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            # bt_navigator answers "Action server is inactive" while it is still
            # activating: on the 4-core Pi that window is 2-3 s after the
            # lifecycle manager says active.  Retry the same goal a few times
            # instead of writing the rack off.
            self._goal_rejects += 1
            if self._goal_rejects <= 5 and self._last_goal is not None:
                self.get_logger().warning(
                    f'navigation goal rejected; retry {self._goal_rejects}/5 in 2 s')
                self._retry_goal_at = self._secs() + 2.0
                return
            self.get_logger().error('navigation goal rejected (giving up)')
            self._goal_rejects = 0
            self._on_arrival_failed()
            return
        self._goal_rejects = 0
        self._goal_handle = goal_handle
        goal_handle.get_result_async().add_done_callback(self._on_goal_result)

    def _on_goal_result(self, future):
        self._goal_handle = None
        res = future.result()
        status = res.status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._on_arrival()
        else:
            # Nav2 puts the actual controller/planner complaint here; without it
            # a bare "status=6" (ABORTED) is untraceable after the run.
            detail = ''
            try:
                raw = getattr(res.result, 'error_msg', None)
                if raw:
                    detail = bytes(raw).decode('utf-8', 'replace').strip()
            except Exception:
                detail = ''
            goal = getattr(self, '_last_goal', None)
            self.get_logger().warn(
                f'navigation failed (status={status})'
                + (f': {detail}' if detail else '')
                + (f' [goal {goal[0]:.2f},{goal[1]:.2f},{goal[2]:.2f}]' if goal else ''))
            self._on_arrival_failed()

    def _on_arrival(self):
        if self._state == DRIVE_TO_RACK:
            if getattr(self, '_rack_via_pending', False):
                key = self._current_rack.lower()
                pose = self._get_pose()
                if pose is not None:
                    self.get_logger().info(
                        f'staged at ({pose.x:+.3f}, {pose.y:+.3f}); sliding into '
                        f'the pad of rack {self._current_rack}')
                if getattr(self, '_rack_via2_pending', False):
                    self._rack_via2_pending = False
                    v2x = self._param(f'rack_{key}_via2_x')
                    self.get_logger().info(
                        f'second stage at ({v2x:.2f}, '
                        f'{self._param(f"rack_{key}_via2_y"):.2f}) before rack '
                        f'{self._current_rack}')
                    self._drive_to(
                        v2x,
                        self._param(f'rack_{key}_via2_y'),
                        self._param(f'rack_{key}_via2_yaw'))
                    return
                self._rack_via_pending = False
                self._drive_to(
                    self._param(f'rack_{key}_x'),
                    self._param(f'rack_{key}_y'),
                    self._param(f'rack_{key}_yaw'))
                return
            self._set_state(WAIT_RACK_QR)
            self._search_dock_tried = False
            pose = self._get_pose()
            self._wait_pose = None if pose is None else (pose.x, pose.y)
            self._deadline = self._now_plus(self._rack_scan_timeout)
            key = self._current_rack.lower()
            if (self._param(f'rack_{key}_prefer_back')
                    and self._current_rack not in self._rear_tried
                    and self._go_round_back()):
                return
            self.get_logger().info(
                f'at rack {self._current_rack}; waiting for its QR '
                f'(chassis at {pose.x:+.3f}, {pose.y:+.3f}, '
                f'{math.degrees(pose.yaw):+.1f} deg)' if pose is not None else
                f'at rack {self._current_rack}; waiting for its QR')
            cached = self._recent_rack_qr(self._current_rack)
            if cached is not None:
                self.get_logger().info(
                    f'rack QR read on approach: {cached}')
                self._handle_rack_qr(cached)
        elif self._state == DRIVE_TO_REAR_PAD:
            if self._rear_spin_done:
                pose = self._get_pose()
                self.get_logger().info(
                    f'on the rear pad of {self._current_rack}; waiting for its QR')
                self._wait_pose = None if pose is None else (pose.x, pose.y)
                self._set_state(WAIT_RACK_QR)
                self._deadline = self._now_plus(self._rack_scan_timeout)
            else:
                self._rear_spin_done = True
                pose = self._get_pose()
                self._spin_yaw.reset()
                self._spin_want = (None if (pose is None or
                                            self._spin_target is None)
                                   else abs(wrap(self._spin_target - pose.yaw)))
                self._set_state(SPIN_REAR)
        elif self._state == DRIVE_TO_DEST:
            if self._use_docking:
                self._start_dock_slot()
            else:
                self._lift_down()
        else:
            self.get_logger().warn(f'arrival in unexpected state {self._state}')

    def _on_arrival_failed(self):
        if self._state == DRIVE_TO_RACK:
            self._rack_via_pending = False
            self._rack_attempts += 1
            if self._rack_attempts <= self._nav_retries:
                # An action-server timeout on a loaded Pi must not cost a whole
                # rack; the nominal run has ~30 s of margin, so retry more than
                # once (nav_retries, default 2 -> three attempts).
                self.get_logger().warn(
                    f'cannot reach rack {self._current_rack}; retrying '
                    f'({self._rack_attempts}/{self._nav_retries})')
                key = self._current_rack.lower()
                self._drive_to(
                    self._param(f'rack_{key}_x'),
                    self._param(f'rack_{key}_y'),
                    self._param(f'rack_{key}_yaw'))
            elif not self._rack_backed_off:
                # Every retry at the nominal pose failed: the usual reason is a
                # goal that landed inside the rack (rack a few centimetres off
                # the drawing) or a pose the planner cannot reach.  Spend one
                # more attempt 0.30 m further out before skipping the rack.
                key = self._current_rack.lower()
                yaw = self._param(f'rack_{key}_yaw')
                # the approach heading points AT the rack, so "further out" is
                # minus the heading vector
                x = self._param(f'rack_{key}_x') - 0.30 * math.cos(yaw)
                y = self._param(f'rack_{key}_y') - 0.30 * math.sin(yaw)
                self._rack_backed_off = True
                self.get_logger().warn(
                    f'retrying rack {self._current_rack} from 0.30 m further '
                    f'out ({x:.2f}, {y:.2f})')
                self._drive_to(x, y, yaw)
            else:
                letter = self._current_rack
                if letter not in self._rear_tried and self._go_round_back():
                    self.get_logger().warn(
                        f'cannot reach the front of rack {letter}; trying the '
                        f'back face instead of skipping it')
                    return
                self.get_logger().warn(
                    f'giving up on rack {letter} after '
                    f'{self._rack_attempts} attempts')
                self._next_rack()
        elif self._state == DRIVE_TO_DEST:
            self._dest_attempts += 1
            if self._dest_attempts <= self._nav_retries:
                self.get_logger().warn(
                    f'retrying the destination '
                    f'({self._dest_attempts}/{self._nav_retries})')
                self._drive_to(*self._destination_pose())
            else:
                # Do not throw away the rest of the match: put the rack down
                # here (it will not count) and go on with the next one.
                self.get_logger().warn(
                    'cannot reach the drop slot; lowering the rack here')
                self._delivery_counts = False
                self._lift_down()

    # ---------------------------------------------------------------- timer

    def _on_tick(self):
        self._drain_mailbox()
        if self._retry_goal_at is not None and self._secs() >= self._retry_goal_at:
            self._retry_goal_at = None
            if self._last_goal is not None:
                self._navigate_to(*self._last_goal)
        if self._state == DONE:
            return
        now = self.get_clock().now()

        if self._state == WAIT_START:
            # Sweep towards the START plate, not in a fixed sense: the plate is
            # at a known field position, so the bearing error says which way is
            # short.  From the nominal pose it is 41 deg off the nose and the
            # short way takes 1.2 s; a fixed +wz sweep took 15.1 s because it
            # went the long way round.
            pose = self._get_pose()
            if pose is None:
                return
            if self._assume_at_start:
                # No camera: trust the map->odom pin and start the mission
                # instead of sweeping for a START plate that never appears.
                self.get_logger().info(
                    'assume_at_start: skipping the START plate sweep')
                self._cmd(0.0, 0.0)
                self._begin_mission()
                return
            if self._start_seen:
                # Swing back to the driving heading before the first leg: starting
                # a leg at an angle is what made the chassis sweep into rack legs.
                back = wrap(self._drive_yaw - pose.yaw)
                if abs(back) < 0.05:
                    self._cmd(0.0, 0.0)
                    self._start_seen = False
                    self._start_sweep_at = None
                    self._begin_mission()
                else:
                    self._cmd(0.0, max(-0.5, min(0.5, 2.5 * back)), 0.0)
                return
            if self._start_sweep_at is None:
                self._start_sweep_at = now + Duration(seconds=1.5)
            if now >= self._start_sweep_at:
                rel = wrap(math.atan2(self._start_qr[1] - pose.y,
                                      self._start_qr[0] - pose.x) - pose.yaw)
                if abs(rel) < 0.05:
                    self._cmd(0.0, 0.0)
                else:
                    self._cmd(0.0, max(-self._scan_w, min(self._scan_w, 1.5 * rel)), 0.0)
            return
        if self._mission_timed_out():
            self._finish('mission timeout')
            return

        self._fast_ticks += 1
        if self._fast_ticks % 10 == 0 and self._state in (
                DRIVE_TO_RACK, WAIT_RACK_QR, DOCK_RACK):
            self._qr_fast(True)      # keep the QR scanner in fast mode (1 Hz refresh)

        if self._state in (DRIVE_TO_RACK, DRIVE_TO_DEST, DRIVE_TO_REAR_PAD):
            if self._direct and self._route:
                self._follow_route()
                return
            if self._arrive_at is not None and now >= self._arrive_at:
                self._arrive_at = None
                self._on_arrival()
        elif self._state in (DOCK_RACK, DOCK_SLOT, EXIT_SLOT):
            # Dry run / no TF: nothing moves, the dock simply takes a moment.
            if (self._dock is None and self._arrive_at is not None
                    and now >= self._arrive_at):
                self._arrive_at = None
                self._dock_finished(ok=True)
        elif self._state == WAIT_RACK_QR:
            if now >= self._deadline:
                if not self._search_dock_tried and self._geometry_seen:
                    # The plate is only readable between 0.43 m and 0.56 m, and dead
                    # reckoning is routinely 0.2-0.3 m too far away by the third
                    # rack, so the approach pose sees nothing at all.  Hand over to
                    # DOCK_RACK: its first act is the same creep search, which walks
                    # the plate back into range before anyone gives up.
                    self._search_dock_tried = True
                    self.get_logger().info(
                        f'rack {self._current_rack}: no plate at the approach pose; '
                        f'creeping in to look for it')
                    self._start_dock_rack()
                    return
                if (self._current_rack not in self._rear_tried
                        and self._go_round_back()):
                    return
                self.get_logger().warn(
                    f'no rack QR within {self._rack_scan_timeout:.0f} s; '
                    f'skipping rack {self._current_rack}')
                self._next_rack()
        elif self._state == SPIN_REAR:
            pose = self._get_pose()
            if pose is None or self._spin_target is None:
                return
            err = wrap(self._spin_target - pose.yaw)
            # the encoders slip while spinning; if the scan already
            # counted the wanted turn, stop here rather than overshoot
            fresh = (self._spin_yaw_t is not None and
                     (self.get_clock().now() - self._spin_yaw_t).nanoseconds < 1.0e9)
            if (self._spin_yaw.ok and fresh and self._spin_want is not None
                    and self._spin_yaw.angle >= self._spin_want):
                if abs(err) >= self._spin_tol:
                    self.get_logger().info(
                        f'lidar counted {math.degrees(self._spin_yaw.angle):.0f} deg turned against a wanted '
                        f'{math.degrees(self._spin_want):.0f} deg; stopping although the encoders say '
                        f'{math.degrees(abs(err)):.0f} deg short')
                err = 0.0
            if abs(err) < self._spin_tol:
                self._cmd(0.0, 0.0)
                if self._rear_leg2 is not None:
                    # The turn was made away from the wall; slide onto the pad
                    # with the heading held, so this is a translation, not a turn.
                    leg2 = self._rear_leg2
                    self._rear_leg2 = None
                    self.get_logger().info(
                        f'turned clear of the wall; sliding onto the rear pad '
                        f'({leg2[0]:.2f}, {leg2[1]:.2f})')
                    self._set_state(DRIVE_TO_REAR_PAD)
                    self._drive_to(*leg2)
                    return
                self.get_logger().info(
                    f'now facing the back face (yaw {pose.yaw:+.2f}); '
                    f'waiting for the rear QR')
                self._wait_pose = (pose.x, pose.y)
                self._set_state(WAIT_RACK_QR)
                self._deadline = self._now_plus(self._rack_scan_timeout)
            else:
                self._cmd(0.0, math.copysign(min(self._spin_w, 2.0 * abs(err)), err))
        elif self._state == SPIN_BACK:
            pose = self._get_pose()
            if pose is None:
                return
            pad = self._rear_pose(self._current_rack)
            if pad is not None and not self._spin_back_at_pad:
                cmd = strafe_cmd(pose, (pad[0], pad[1]), pose.yaw,
                                 v_max=self._v_servo)
                if cmd[2]:
                    self._spin_back_at_pad = True
                    self._cmd(0.0, 0.0)
                else:
                    self._cmd(cmd[0], 0.0, cmd[1])
                return
            err = wrap(self._front_yaw + math.pi - pose.yaw)
            if abs(err) < self._spin_tol:
                self._cmd(0.0, 0.0)
                self._face_yaw = self._front_yaw
                self.get_logger().info(
                    f'back to the front heading (yaw {pose.yaw:+.2f}); driving to '
                    f'the destination')
                self._drive_to_destination()
            else:
                self._cmd(0.0, math.copysign(min(self._spin_w, 2.0 * abs(err)), err))
        elif self._state in (LIFT_UP, LIFT_DOWN):
            if not self._lift_ack_ok(now):
                return
            if now >= self._deadline:
                if self._state == LIFT_UP:
                    if abs(wrap(self._face_yaw - self._front_yaw)) > 0.25:
                        # Docked from the back: the chassis now points the wrong
                        # way for every later front plate (and for the END
                        # plate), so turn it back once we are clear of the rack.
                        self._begin_spin_back()
                    else:
                        self._drive_to_destination()
                elif self._use_docking and self._delivery_counts:
                    self._start_exit_slot()
                else:
                    self._delivery_done()
        elif self._state == BACK_OUT:
            if now >= self._back_out_until:
                self._cmd(0.0, 0.0)
                self._finish('lift not acknowledged')
        elif self._state == WAIT_END_QR:
            if now >= self._deadline:
                sweep = self._param('end_sweep_after')
                if sweep > 0.0 and not self._end_swept:
                    self._end_swept = True
                    self._deadline = self._now_plus(sweep)
                    self.get_logger().warn(
                        f'no END QR at the last slot yet; sweeping for {sweep:.0f} s '
                        'to bring it into view')
                    return
                self._finish('END QR not seen in time')
            elif self._end_swept:
                self._cmd(0.0, self._scan_w, 0.0)


    # -------------------------------------------------------------- docking

    def _cmd(self, v, w, vy=0.0):
        msg = Twist()
        msg.linear.x = float(v)
        # Mecanum base: linear.y slides the chassis sideways without turning.  The
        # firmware (motor_control_XYR/mecanum_cmd_vel) reads x/y/z, so leaving it at 0
        # throws away the only reason to have four mecanum wheels.
        msg.linear.y = float(vy)
        msg.angular.z = float(w)
        self._cmd_pub.publish(msg)

    def _qr_fast(self, on):
        self._qr_fast_pub.publish(Bool(data=bool(on)))

    def _get_odom_xy(self):
        """Robot position in the odom frame, or None.

        The odom frame is fed by the wheels alone: it keeps moving while the
        robot is docking, when map->base_link is deliberately frozen.
        """
        if self._tf_buffer is None:
            return None
        try:
            tf = self._tf_buffer.lookup_transform('odom', 'base_link', Time())
        except Exception:  # noqa: BLE001 - extrapolation etc.
            return None
        return (tf.transform.translation.x, tf.transform.translation.y)

    def _get_pose(self, stamp=None):
        """Robot pose in the map frame (None until TF is available)."""
        if self._tf_buffer is None:
            return None
        try:
            if stamp is None:
                when = Time()
            else:
                when = Time(seconds=int(stamp[0]), nanoseconds=int(stamp[1]),
                            clock_type=ClockType.ROS_TIME)
            tf = self._tf_buffer.lookup_transform('map', 'base_link', when)
        except Exception:  # noqa: BLE001 - extrapolation etc.
            if stamp is not None:
                return self._get_pose(None)
            return None
        q = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return Pose2D(tf.transform.translation.x + self._pose_fix[0],
                      tf.transform.translation.y + self._pose_fix[1],
                      yaw)

    def _secs(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _begin_dock(self, kind):
        self._hand_over()
        self._deadline = self._now_plus(self._dock_timeout)
        self._arrive_at = None
        # The docking servo only needs a pose, not Nav2.  On the bench (use_nav2 false,
        # fake_base + TF in place) it has one, and skipping the servo there meant the
        # lift went up wherever the approach pose happened to be -- half a metre short
        # of the rack -- instead of under the rack.
        if self._tf_buffer is None or self._get_pose() is None:
            self._dock = None
            self._arrive_at = self._now_plus(self._dry_run_dock_time)
            return False
        self._dock = {'kind': kind, 't0': self._secs(), 'no_pose_since': None}
        return True

    def _begin_spin_back(self):
        """After a rear dock: reverse to the pad, then turn back to the front face."""
        nxt = self._queue[0] if self._queue else None
        if nxt is None:
            # Last rack: drop it without turning.  The END plate sits behind the camera
            # at that point, but SPIN_END turns the base at the standoff - where nothing
            # is carried and the spot is clear - so it costs the same and is safer.
            pose = self._get_pose()
            if pose is not None:
                self._drop_yaw = (0.0 if abs(wrap(pose.yaw)) < math.pi / 2
                                  else self._front_yaw + math.pi)
            self.get_logger().info(
                'last rack: dropping without turning; SPIN_END will do the final turn')
            self._drive_to_destination()
            return
        if nxt is not None and self._param(f'rack_{nxt.lower()}_prefer_back'):
            # The next rack is taken from the back too: the base already points the
            # right way, so there is nothing to spin.  Keep that heading through the
            # drop (the robot reverses into the slot) instead of turning 180 deg at
            # every pad, which is what makes the whole rear chain cost one spin only.
            self._spin_back_at_pad = False
            pose = self._get_pose()
            if pose is not None:
                # Keep the heading the base already has: nose-out (0) if it points +x,
                # otherwise the usual nose-in.  The hook ends on the slot centre either
                # way, so only the approach direction changes.
                self._drop_yaw = (0.0 if abs(wrap(pose.yaw)) < math.pi / 2
                                  else self._front_yaw + math.pi)
            self.get_logger().info(
                f'next rack {nxt} is taken from the back as well; no spin needed '
                f'(dropping nose-out at yaw {self._drop_yaw:+.2f})')
            self._drive_to_destination()
            return
        pad = self._rear_pose(self._current_rack)
        self._spin_back_at_pad = False
        self.get_logger().info(
            'docked from the back; reversing to the pad and turning back '
            f'to the front face ({self._front_yaw:+.2f})')
        if pad is None:
            self._spin_back_at_pad = True     # nothing to reverse to; turn here
        self._set_state(SPIN_BACK)

    def _rear_pose(self, letter):
        """Pad behind the rack where a 180 deg spin is safe (from game_params)."""
        if not self._rear_enabled:
            return None
        key = letter.lower()
        vals = []
        for name in ('rear_x', 'rear_y', 'rear_yaw'):
            try:
                vals.append(float(self.get_parameter(f'rack_{key}_{name}').value))
            except Exception:          # noqa: BLE001 - parameter not generated
                return None
        if abs(vals[0]) < 1e-6 and abs(vals[1]) < 1e-6:
            return None
        return tuple(vals)

    def _spin_point(self, pad):
        """Where the 180 deg turn actually happens.

        A turn swings the chassis corners (0.150 m) plus the rack diagonals
        (0.189 m) around the robot, so a pad closer than rear_spin_clear to a
        side wall cannot be turned on.  Turn at the standoff point instead and
        slide the last few centimetres sideways onto the pad.
        """
        clear = float(self._param('rear_spin_clear'))
        depth = float(self._param('field_y'))
        x, y, yaw = pad
        if y < clear:
            return (x, clear, yaw)
        if y > depth - clear:
            return (x, depth - clear, yaw)
        return tuple(pad)

    def _go_round_back(self):
        """Front face unreadable: drive to the pad behind the rack, spin there.

        DISABLED 2026-11-26.  Every path that used to call this -- the front-read
        failure at the rack, the WAIT_RACK_QR deadline, the per-rack prefer_back
        flag, the resume-after-skip case (lines 646, 1056, 1126, 1238) -- now gets
        False and skips the rack instead.  Getting round the back needs a 180 deg
        turn in the 0.10-0.18 m gap between two racks: on 2026-11-26 04:03 that
        turn is what lost rack A, and a skipped rack costs one delivery while a
        clipped leg costs the mission.  The front plate is the only one we read.
        """
        return False

        pad = self._rear_pose(letter)
        if pad is None:
            return False
        self._rear_tried.add(letter)
        self._face_yaw = wrap(self._front_yaw + math.pi)
        self._spin_target = pad[2]
        turn = self._spin_point(pad)
        self._rear_leg2 = None
        self._rear_spin_done = False
        if (round(turn[0], 3), round(turn[1], 3)) != (round(pad[0], 3), round(pad[1], 3)):
            self._rear_leg2 = (pad[0], pad[1], pad[2])
            self.get_logger().info(
                f'rack {letter}: rear pad ({pad[0]:.2f}, {pad[1]:.2f}) is too close '
                f'to the wall to turn on; spinning at ({turn[0]:.2f}, {turn[1]:.2f}) '
                f'then sliding onto the pad')
        else:
            self.get_logger().info(
                f'rack {letter}: no QR on the front face; going round to the back '
                f'({pad[0]:.2f}, {pad[1]:.2f}) and spinning 180 deg')
        self._set_state(DRIVE_TO_REAR_PAD)
        self._drive_to(turn[0], turn[1], turn[2])
        return True

    @staticmethod
    def _dock_target(dock):
        """Point the chassis centre has to reach for this docking step."""
        cx, cy = dock['centre']
        sg = dock.get('s_goal', 0.0)
        h = dock.get('heading', math.pi)
        return (cx + sg * math.cos(h), cy + sg * math.sin(h))

    def _start_dock_rack(self):
        letter = self._current_rack
        self._hand_over()
        self._set_state(DOCK_RACK)
        if not self._begin_dock('rack'):
            return
        # A rack dock is not a 25 s manoeuvre any more: it stands still for
        # rack_hold, then hunts the plate by turning in place through five
        # offsets (up to ~20 s), then servos, then pushes 0.55 m.  With the
        # shared 25 s budget the push was killed 7.5 s in, every time
        # (2026-11-26 06:10: dock started 62.88, failed 87.92 = 25.04 s).
        self._deadline = self._now_plus(float(self._param('rack_dock_timeout')))
        key = letter.lower()
        self._dock.update({
            'phase': 'servo', 'letter': letter, 'plates': [], 'last_det_ns': 0,
            'seen': False, 'last_seen': self._secs(),
            'backoff_until': None, 'backoff_done': False,
            'hold_until': self._secs() + float(self._param('rack_hold')),
            'turn_from': None, 'turn_offsets': [], 'turn_i': 0, 'turn_settle': None,
            'centre': (self._param(f'rack_{key}_cx'),
                       self._param(f'rack_{key}_cy')),
            'heading': wrap(self._face_yaw + math.pi),
            's_goal': -self._lift_offset,
            'source': 'nominal',
        })
        self.get_logger().info(
            f'docking with rack {letter}: centring on its QR plate')

    def _start_dock_slot(self):
        x, y, yaw = self._destination_pose()
        self._set_state(DOCK_SLOT)
        if not self._begin_dock('slot'):
            return
        # hook centre (lift_offset ahead of base_link) must end on the slot centre
        self._dock.update({'centre': (x, y), 'heading': yaw,
                           's_goal': -self._lift_offset, 'speed': self._v_line})
        self.get_logger().info(f'driving into the slot at ({x:.2f}, {y:.2f})')

    def _start_exit_slot(self):
        x, y, yaw = self._destination_pose()
        self._set_state(EXIT_SLOT)
        if not self._begin_dock('exit'):
            return
        # s runs along `heading`, so leaving the slot towards +x is -stage when the
        # nose points -x and +stage when it points +x (a nose-out drop).
        out = 1.0 if abs(wrap(yaw)) < math.pi / 2 else -1.0
        self._dock.update({'centre': (x, y), 'heading': yaw,
                           's_goal': out * self._stage_distance,
                           'speed': self._v_exit})

    def _turn_offsets(self):
        """Yaw offsets for the rack search, in radians, in visit order.

        Each step is small (rack_turn_step) and the swing is bounded by
        rack_turn_amp, because a rack stands 0.10-0.18 m from its neighbours and
        the nose has to stay inside the lane.  The plan ends back on the original
        heading so a failed search never leaves the chassis crooked.
        """
        step = math.radians(abs(float(self._param('rack_turn_step'))))
        amp = math.radians(abs(float(self._param('rack_turn_amp'))))
        if step < 1e-3 or amp < step:
            return []
        out, k = [], 1
        while k * step <= amp + 1e-6:
            out.append(+k * step)
            out.append(-k * step)
            k += 1
        out.append(0.0)
        return out

    def _dock_finished(self, ok):
        """A docking motion ended (or timed out): move the mission on."""
        self._cmd(0.0, 0.0)
        state = self._state
        dock = self._dock
        self._dock = None
        if state == DOCK_RACK:
            if ok:
                if (dock is not None and dock.get('source') == 'QR'
                        and self._param('pose_reanchor')):
                    key = (self._current_rack or '').lower()
                    cx = self._param(f'rack_{key}_cx')
                    cy = self._param(f'rack_{key}_cy')
                    if cx or cy:
                        # The servoing put the chassis on the rack centre, so the
                        # difference between where the QR says it is and where the
                        # geometry says it must be is *either* map drift *or* a rack
                        # that was left off its mark.  Only the first is ours to fix:
                        # the destination slots are blueprint coordinates, so a large
                        # correction here moves the drop zone along with the rack.
                        dx = cx - dock['centre'][0]
                        dy = cy - dock['centre'][1]
                        limit = float(self._param('reanchor_max'))
                        if math.hypot(dx, dy) <= limit:
                            self._pose_fix[0] += dx
                            self._pose_fix[1] += dy
                            self.get_logger().info(
                                f'pose re-anchored on rack {self._current_rack}: '
                                f'({dx:+.3f}, {dy:+.3f}) m, running fix '
                                f'({self._pose_fix[0]:+.3f}, {self._pose_fix[1]:+.3f})')
                        else:
                            self.get_logger().warn(
                                f'rack {self._current_rack} is {math.hypot(dx, dy):.3f} m '
                                f'off its blueprint spot; not re-anchoring (that would '
                                f'drag the destination slots with it)')
                self._lift_up()
            else:
                self._qr_fast(False)
                # Front plate only.  If it cannot be read, count it and skip the
                # rack -- never go round the back: that needs a 180 deg turn in the
                # 0.10-0.18 m gap between two rack legs, which is how rack A was
                # lost at 04:03 on 2026-11-26.  One skipped delivery beats a crash.
                self.get_logger().warn(
                    f'docking with rack {self._current_rack} failed on its front '
                    f'face; skipping it (this run never drives round the back)')
                self._next_rack()
        elif state == DOCK_SLOT:
            if not ok:
                self.get_logger().warn('slot docking timed out; lowering here')
            self._lift_down()
        elif state == EXIT_SLOT:
            if not ok:
                self.get_logger().warn('backing out of the slot timed out')
            self._delivery_done()

    def _on_motion_tick(self):
        if self._state == SPIN_END:
            # Only needed when a rear dock left the base facing +x: the END plate is behind
            # the camera, so turn on the spot at the standoff point (nothing is carried and
            # the point is clear) and go back to waiting for the plate.
            pose = self._get_pose()
            if pose is not None:
                err = wrap(self._front_yaw + math.pi - pose.yaw)
                if abs(err) < 0.05:
                    self._cmd(0.0, 0.0)
                    self._set_state(WAIT_END_QR)
                else:
                    self._cmd(0.0, math.copysign(min(self._spin_w, 2.0 * abs(err)), err))
            return
        if self._state == WAIT_END_QR and self._end_use_pose:
            # Slide in front of the END plate instead of turning to look for it:
            # line up in y first (clear of the delivered racks), then close in on x.
            pose = self._get_pose()
            if pose is not None:
                heading = wrap(self._front_yaw + math.pi)
                # fixed destination centre, not the last drop slot: the slot-based point
                # can sit 0.15 m from a delivered rack, and the base spins here
                if self._end_pad is not None:
                    tx, ty, want_yaw = self._end_pad
                else:
                    dx_end = self._param('destination_x')
                    dy_end = self._param('destination_y')
                    tx, ty = dx_end + self._end_standoff, dy_end
                    want_yaw = heading
                # Three phases, not two.  Lining up in y and then closing in on x
                # drives straight through the END post: it stands on the destination
                # edge (y 0.30..0.42) and the last drop slot is west of it, so the
                # x-run at y = ty crossed it by 5.8 cm (measured in the replay).
                # Drop to a lane above the post, run east along it, then step down.
                lane_y = ty + 0.26
                if pose.x < tx - 0.06:
                    # still west of the pad: climb to the lane, then run east along it
                    target = (pose.x, lane_y) if pose.y < lane_y - 0.06 else (tx, lane_y)
                else:
                    target = (tx, ty)
                vx, vy, done = strafe_cmd(pose, target, pose.yaw, v_max=0.10)
                if not done:
                    self._cmd(vx, 0.0, vy)
                    return
                # Standing in front of the END plate with the camera looking the wrong way
                # (happens after a rear dock, where the base was spun 180 deg): turn on the
                # spot here.  Nothing is carried at this point and the standoff point is
                # clear, so this is the second (and last) sanctioned rotation.
                err = wrap(want_yaw - pose.yaw)
                if abs(err) > 0.25:
                    self._set_state(SPIN_END)
                else:
                    self._cmd(0.0, 0.0)
                return
        if (self._state == WAIT_END_QR and self._use_nav2
                and self._end_spin_w != 0.0):
            self._cmd(0.0, self._end_spin_w)     # sweep the camera over the field
            return
        if (self._state == WAIT_RACK_QR and self._use_docking
                and self._current_rack in self._rear_tried
                and not self._rear_backoff_done):
            waited = self._secs() - self._state_t0 - self._sweep_delay
            if self._rear_backoff_until is None and waited > 1.0:
                # Too close puts the plate above the frame and a sweep will not
                # help: back off 0.11 m first, then wait.
                self._rear_backoff_until = self._secs() + float(
                self._param('rear_backoff_time'))
                self.get_logger().info(
                    'rear pad: no plate in frame, backing off to reframe')
            if self._rear_backoff_until is not None:
                if self._secs() < self._rear_backoff_until:
                    self._cmd(-0.08, 0.0)
                    return
                self._rear_backoff_done = True
                pose = self._get_pose()
                if pose is not None:
                    self._wait_pose = (pose.x, pose.y)
                self._cmd(0.0, 0.0)
        if self._state == WAIT_RACK_QR and self._use_docking:
            # Stand still in front of the rack: no strafe (the old rack_scan_strafe
            # pushed the body into the leg gap) and no head swinging.  Let
            # rack_scan_timeout run out, then DOCK_RACK turns in place to search.
            self._cmd(0.0, 0.0)
            return
        if (self._state == WAIT_RACK_QR and self._use_nav2 and self._use_docking
                and self._sweep_w != 0.0):
            waited = self._secs() - self._state_t0 - self._sweep_delay
            if waited > 0.0:
                # left, right, right, left: visits +0.5, 0, -0.5, 0 rad
                phase = int(waited / self._sweep_period) % 4
                self._cmd(0.0, self._sweep_w * (1.0, -1.0, -1.0, 1.0)[phase])
            return
        dock = self._dock
        if dock is None or self._state not in (DOCK_RACK, DOCK_SLOT, EXIT_SLOT):
            return
        if self.get_clock().now() >= self._deadline:
            # say WHICH clock ran out: a silent skip looked like a geometry
            # failure for three runs in a row
            self.get_logger().warn(
                'docking with rack %s ran out of time (phase %s)'
                % (dock.get('letter', '?'), dock.get('phase', '?'))
                if dock.get('kind') == 'rack'
                else 'slot docking ran out of time (phase %s)'
                % dock.get('phase', '?'))
            self._dock_finished(ok=False)
            return
        pose = self._get_pose()
        if pose is None:
            self._cmd(0.0, 0.0)
            if dock['no_pose_since'] is None:
                dock['no_pose_since'] = self._secs()
            elif self._secs() - dock['no_pose_since'] > 2.0:
                self.get_logger().error('no map -> base_link TF; docking aborted')
                self._dock_finished(ok=False)
            return
        dock['no_pose_since'] = None

        if dock['kind'] == 'rack':
            self._tick_dock_rack(dock, pose)
        else:
            v, vy, done = strafe_cmd(
                pose, self._dock_target(dock), pose.yaw, v_max=dock['speed'])
            if done:
                self._dock_finished(ok=True)
            else:
                self._cmd(v, 0.0, vy)

    def _tick_dock_rack(self, dock, pose):
        prefix = f'RACK{dock["letter"]}_'
        heading = wrap(self._face_yaw + math.pi)   # drive INTO the rack
        now = self._secs()

        if dock['phase'] == 'enter':
            # Push the hook under the rack by a MEASURED distance, not towards a map
            # point.  The QR just told us exactly how far the plate is, so the rest
            # is pure geometry; a map point instead carries the 0.2 m map drift
            # straight into the lift (2026-11-25: the hook ended up past the rack
            # and the lift missed, on A and on B).
            want = dock.get('enter_dist')
            if want is None:
                want = (self._stop_range + self._plate_to_center
                        + self._camera_forward - self._lift_offset)
                want = max(0.0, min(0.90, want))
                dock['enter_dist'] = want
                odom_xy = self._get_odom_xy()
                dock['enter_odom'] = odom_xy is not None
                dock['enter_from'] = odom_xy or (pose.x, pose.y)
                dock['enter_yaw'] = pose.yaw
                self.get_logger().info(
                    f'under-rack push for rack {dock["letter"]}: {want:.3f} m '
                    f'(stop_range {self._stop_range:.3f} + plate '
                    f'{self._plate_to_center:.3f} + camera '
                    f'{self._camera_forward:.3f} - lift {self._lift_offset:.3f})')
            cur = self._get_odom_xy() if dock.get('enter_odom') else None
            fx, fy = cur or dock['enter_from']
            moved = math.hypot(fx - dock['enter_from'][0],
                               fy - dock['enter_from'][1])
            left_to_go = want - moved
            if left_to_go <= 0.015:
                self.get_logger().info(
                    f'under rack {dock["letter"]}: pushed {moved:.3f} m of '
                    f'{want:.3f} m (centre from {dock["source"]})')
                self._dock_finished(ok=True)
                return
            v = min(self._v_line, max(0.045, 0.7 * left_to_go))
            # hold the entry heading: a little lateral trim keeps the hook centred
            err = wrap(pose.yaw - dock.get('enter_yaw', pose.yaw))
            vy = max(-0.030, min(0.030, -0.5 * err))
            self._cmd(v, 0.0, vy)
            return

        # ---- servo phase: keep the QR plate centred until it is stop_range ahead
        det = self._latest_detection(prefix)
        if det is not None and det['rx_ns'] != dock['last_det_ns']:
            dock['last_det_ns'] = det['rx_ns']
            dock['seen'] = True
            dock['last_seen'] = now
            det_pose = self._get_pose((det.get('sec', 0), det.get('nanosec', 0))) or pose
            if det['fwd'] < float(self._param('rack_qr_far')):
                dock['plates'].append(plate_in_map(
                    det_pose, self._camera_forward, det['fwd'], det['left']))
                del dock['plates'][:-8]

        plates = dock['plates']
        if (len(plates) < 3 and dock.get('hold_until') is not None
                and now < dock['hold_until']):
            # Hold still on arrival: a moving body smears the code across the
            # sensor, and the decoder wants one quiet frame.  det keeps filling
            # plates meanwhile, so three of them take over straight after the hold.
            self._cmd(0.0, 0.0)
            return
        if len(plates) >= 3:
            dock['hold_until'] = None
            # Control on the median plate position seen from the CURRENT pose:
            # no latency, and it keeps working when the plate leaves the image.
            xs = sorted(p[0] for p in plates)
            ys = sorted(p[1] for p in plates)
            est = (xs[len(xs) // 2], ys[len(ys) // 2])
            cam_x = pose.x + self._camera_forward * math.cos(pose.yaw)
            cam_y = pose.y + self._camera_forward * math.sin(pose.yaw)
            dx, dy = est[0] - cam_x, est[1] - cam_y
            fwd = dx * math.cos(pose.yaw) + dy * math.sin(pose.yaw)
            left = -dx * math.sin(pose.yaw) + dy * math.cos(pose.yaw)
            v, vy, done = strafe_servo(left, fwd, self._stop_range,
                                       v_max=self._v_servo)
            if done:
                dock['centre'] = rack_centre_from_plate(
                    est, self._plate_to_center, self._face_yaw,
                    self._qr_offset(self._current_rack))
                dock['source'] = 'QR'
                dock['phase'] = 'enter'
                self._cmd(0.0, 0.0)
                self.get_logger().info(
                    f'plate centred; rack centre ({dock["centre"][0]:.3f}, '
                    f'{dock["centre"][1]:.3f}) from the QR')
            else:
                # Centre only once the chassis is inside the lane.  Rack A sits
                # 0.803 m from D, and out at the approach the chassis still overlaps
                # D in x, so strafing there drags the body through D's legs.  Drive
                # straight in until the nose is clear, then line up and push on.
                if (self._current_rack in self._narrow
                        and fwd > 0.34 and abs(left) > 0.04):
                    vy = 0.0
                self._cmd(v, 0.0, vy)
            return

        # not enough QR geometry yet.  Nothing below moves the chassis sideways,
        # backwards, or round to the far side of the rack: the front plate is the
        # only one this mission reads.  Stand still first (the hold above), then
        # swing the nose in small steps, holding still long enough between steps
        # for the decoder to see a quiet frame.
        if dock['seen'] and (now - dock['last_seen']) < 1.5:
            self._cmd(0.0, 0.0)      # a live sighting beats the search
            return
        waited = now - (dock['last_seen'] if dock['seen'] else dock['t0'])
        rate = abs(float(self._param('rack_turn_rate')))
        settle = float(self._param('rack_turn_settle'))
        if dock.get('turn_from') is None:
            dock['turn_from'] = pose.yaw
            dock['turn_offsets'] = self._turn_offsets()
            dock['turn_i'] = 0
            dock['turn_settle'] = None
            plan = ', '.join('%+.0f' % math.degrees(o) for o in dock['turn_offsets'])
            self.get_logger().info(
                f'rack {dock["letter"]}: no plate in frame after standing still; '
                f'turning in place slowly through [{plan}] deg')
        offsets = dock.get('turn_offsets') or []
        if dock['turn_i'] < len(offsets):
            target = wrap(dock['turn_from'] + offsets[dock['turn_i']])
            err = wrap(target - pose.yaw)
            if dock['turn_settle'] is not None:
                if now < dock['turn_settle']:
                    self._cmd(0.0, 0.0)
                else:
                    dock['turn_i'] += 1
                    dock['turn_settle'] = None
                return
            if abs(err) < 0.03:
                self._cmd(0.0, 0.0)
                dock['turn_settle'] = now + settle
            else:
                self._cmd(0.0, math.copysign(min(rate, 2.0 * abs(err)), err))
            return
        self._cmd(0.0, 0.0)
        if waited > self._servo_acquire_timeout:
            if self._geometry_seen:
                # The scanner works, but THIS rack's plate is not in view: the robot
                # is probably not at that rack (stale QR cache, wrong coordinates).
                # Driving blindly under whatever stands there would be worse than
                # skipping the rack.
                self.get_logger().warn(
                    f'rack {dock["letter"]}: its QR plate is not in view although '
                    f'the scanner works; giving up on this rack')
                self._dock_finished(ok=False)
                return
            self.get_logger().warn(
                'no QR geometry on /qr_detection; docking on the nominal rack centre')
            dock['phase'] = 'enter'
            dock['source'] = 'nominal'

    # -------------------------------------------------------------- helpers

    def _mission_timed_out(self):
        if self._mission_start is None:
            return False
        elapsed = (self.get_clock().now() - self._mission_start).nanoseconds
        return elapsed >= self._mission_timeout * 1e9

    def _now_plus(self, seconds):
        return self.get_clock().now() + Duration(seconds=seconds)

    def _next_rack_pose(self):
        """Approach pose of the rack that follows the one on the plate.

        None on the last rack: there is nothing to drive to, so the departure
        cost of the slot does not matter."""
        order = list(self._rack_order or ())
        cur = self._current_rack
        if not order or cur is None or cur not in order:
            return None
        nxt = order.index(cur) + 1
        if nxt >= len(order):
            return None
        key = order[nxt].lower()
        x = self._param(f'rack_{key}_x')
        y = self._param(f'rack_{key}_y')
        if x is None or y is None:
            return None
        return (float(x), float(y))

    def _exit_cost(self, sx, sy, target, slot_xy):
        """Cost of the leg that leaves a slot, and whether it had to fall back.

        The rack we are about to drop stays put in that slot, so it is in the
        obstacle list under the name ``dropped``.  A fallback here is exactly the
        straight-line-through-the-rack failure, so it is scored as a veto."""
        points = self._destination_points or ()
        obstacles = {}
        for letter, (cx, cy) in self._nominal_racks().items():
            if letter in self._delivered or letter == self._current_rack:
                continue
            obstacles[letter] = (cx, cy)
        for j in sorted(self._slots_used):
            if j < len(points):
                obstacles[f'parked{j}'] = (points[j][0], points[j][1])
        obstacles['dropped'] = slot_xy
        fell_back = []
        pts = plan_route(sx, sy, target[0], target[1], obstacles,
                         0.1245, 0.1045, pad=0.06,
                         on_fallback=lambda *a: fell_back.append(1))
        length = sum(math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
                     for i in range(len(pts) - 1))
        return length, bool(fell_back)

    def _plan_slots(self):
        """Assign every rack to a slot once, by shortest total path.

        Picking the nearest slot rack by rack is a trap: each step looks fine and
        the run still crosses the field twice.  Four racks is 24 permutations, so
        score them all -- start, A's approach, its slot, B's approach, ... -- and
        keep the cheapest.  The last slot also decides how far the robot has to
        travel to the END plate.
        """
        self._slot_plan = {}
        points = self._destination_points
        racks = [k for k in self._rack_order if k not in self._delivered]
        if not points or len(points) != len(racks):
            return
        appr = {}
        for k in racks:
            kk = k.lower()
            appr[k] = (self._param(f'rack_{kk}_x'), self._param(f'rack_{kk}_y'))
        pose = self._get_pose()
        start = (pose.x, pose.y) if pose is not None else appr[racks[0]]
        best = None
        rows = {}
        for i, (x, y, _yaw) in enumerate(points):
            rows.setdefault(round(y, 1), []).append((x, i))

        def feasible(perm):
            # A row is entered from +x, so the deeper slot has to be filled first;
            # otherwise the rack dropped beside it blocks the way back out.
            for same in rows.values():
                for xa, ia in same:
                    for xb, ib in same:
                        if xa < xb:
                            if perm.index(ia) > perm.index(ib):
                                return False
            return True

        for perm in itertools.permutations(range(len(points))):
            if not feasible(perm):
                continue
            total = math.hypot(appr[racks[0]][0] - start[0],
                               appr[racks[0]][1] - start[1])
            for i, si in enumerate(perm):
                sx, sy = points[si][0], points[si][1]
                total += math.hypot(appr[racks[i]][0] - sx, appr[racks[i]][1] - sy)
                if i + 1 < len(racks):
                    total += math.hypot(sx - appr[racks[i + 1]][0],
                                        sy - appr[racks[i + 1]][1])
            if best is None or total < best[0]:
                best = (total, perm)
        if best is None:
            return
        self._slot_plan = {k: best[1][i] for i, k in enumerate(racks)}
        self.get_logger().info(
            'slot plan: %s (%.2f m)' % (
                ', '.join('%s->%d' % (k, self._slot_plan[k] + 1) for k in racks),
                best[0]))

    def _choose_slot(self):
        """Pick a free drop slot the robot can get into *and* back out of.

        Slots that share a y are one row, and a row can only be entered from +x,
        so the slot with the smallest x has to be filled before the ones behind
        it.  Among the slots that are still reachable, score the whole trip --
        the leg in plus the leg out towards the next rack -- and take the cheapest.
        A slot whose exit has no collision-free route is vetoed: that is the
        failure that turns into a straight line across the rack we just dropped.
        """
        points = self._destination_points
        if not points:
            return None
        planned = self._slot_plan.get(self._current_rack)
        if planned is not None and planned not in self._slots_used:
            self.get_logger().info(
                f'slot plan says {planned + 1} for rack {self._current_rack}')
            return planned
        pose = self._get_pose()
        rows = {}
        for i, (x, y, _yaw) in enumerate(points):
            rows.setdefault(round(y, 1), []).append((x, i))
        free = [i for i in range(len(points)) if i not in self._slots_used]
        usable = []
        for i in free:
            x, y, _yaw = points[i]
            deeper = [j for xj, j in rows[round(y, 1)] if xj < x and j not in self._slots_used]
            if not deeper:
                usable.append(i)
        if not usable:
            usable = free
        if pose is None:
            return usable[0]
        stage = self._stage_distance
        nxt = self._next_rack_pose()
        rack_xy = None
        if self._current_rack:
            k = self._current_rack.lower()
            rack_xy = (self._param(f'rack_{k}_cx'), self._param(f'rack_{k}_cy'))
        scored = []
        for i in usable:
            x, y, _yaw = points[i]
            # The operator wants the drop nearest the rack it came from, so that
            # straight-line distance sorts first; the whole trip only breaks ties.
            near = math.hypot(x - rack_xy[0], y - rack_xy[1]) if rack_xy else 0.0
            score = math.hypot(x + stage - pose.x, y - pose.y)
            blocked = False
            if nxt is not None:
                out_len, blocked = self._exit_cost(x + stage, y, nxt, (x, y))
                score += out_len + (50.0 if blocked else 0.0)
            scored.append(((1 if blocked else 0, round(near, 3), round(score, 3)), i, near, score))
        best = min(scored, key=lambda t: t[0])
        if len(scored) > 1:
            self.get_logger().info(
                'slot choice: %s -> %d (next rack %s)' % (
                    ', '.join('%d=%.2f/near %.2f%s' % (i + 1, sc, nr, '!' if key[0] else '')
                              for key, i, nr, sc in scored),
                    best[1] + 1,
                    'yes' if nxt is not None else 'none'))
        return best[1]

    def _destination_pose(self):
        """Return (x, y, yaw) for the current delivery."""
        if self._destination_points:
            index = self._slot_index
            if index is None:
                index = len(self._delivered) % len(self._destination_points)
            x, y, yaw = self._destination_points[index]
            if self._drop_yaw is not None:
                yaw = self._drop_yaw
            return (x, y, yaw)
        return (self._param('destination_x'),
                self._param('destination_y'),
                self._param('destination_yaw'))

    def _staging_pose(self):
        """Pose `stage_distance` m in front of the slot (+x side).

        Always on the +x side: that is the only way into the destination zone, and a
        rear-docked rack is delivered by backing in from there without turning.
        """
        x, y, yaw = self._destination_pose()
        return (x + self._stage_distance, y, yaw)

    def _recent_rack_qr(self, letter):
        entry = self._rack_qr_cache.get(letter)
        if entry is None:
            return None
        payload, stamp_ns = entry
        age = (self.get_clock().now().nanoseconds - stamp_ns) / 1e9
        if age > self._rack_qr_cache_time:
            return None
        return payload

    def _parse_destination_points(self, spec):
        points = []
        for chunk in spec.split(';'):
            chunk = chunk.strip()
            if not chunk:
                continue
            values = [value.strip() for value in chunk.split(',')]
            if len(values) != 3:
                self.get_logger().error(
                    f'bad destination point {chunk!r}, expected "x,y,yaw"')
                continue
            try:
                points.append(tuple(float(value) for value in values))
            except ValueError:
                self.get_logger().error(
                    f'bad destination point {chunk!r}, expected "x,y,yaw"')
        return points

    def _qr_offset(self, letter):
        """Lateral offset of the code on THIS rack (0 = use the global value)."""
        per = self._param(f'rack_{letter.lower()}_qr_offset_y')
        return per if abs(per) > 1e-9 else self._qr_offset_y

    def _param(self, name):
        return float(self.get_parameter(name).value)

    def _post_safe_y(self, x, y):
        """Clamp a strafe target so the chassis box misses the START / END posts.

        Only y moves: the search slides sideways without changing the heading and
        every rack is approached along +-x, so the body box is axis aligned here.
        Without this the swing in front of rack D came within 3 mm of the START
        post (measured in the replay, 2026-11-25).
        """
        clear = self._param('post_clearance')
        hx, hy = 0.1144, 0.0945          # chassis half length / half width
        half = 0.06                      # both posts are 12 cm square
        for px, py in ((self._param('start_qr_x'), self._param('start_qr_y')),
                       (self._param('end_qr_x'), self._param('end_qr_y'))):
            if abs(x - px) > hx + half + clear:
                continue
            top = py + half + hy + clear
            bot = py - half - hy - clear
            if bot <= y <= top:
                y = top if (y - py) >= 0.0 else bot
        return y

    def _publish_score(self):
        self._score_pub.publish(
            Int32(data=len(self._delivered) * POINTS_PER_SHIPMENT))


def main(args=None):
    rclpy.init(args=args)
    node = GameManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
