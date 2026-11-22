"""Run the REAL game_manager_node.py without ROS, in a small kinematic world.

Faked   : rclpy (clock, timers, publishers, subscriptions, action client), TF, Nav2
          (a goal "teleports" the robot after a travel time, with Nav2-sized error),
          the QR camera (visibility cone, range, noise) and the lift / grab.
Real    : every line of game_manager_node.py and motion.py.

World frame = the map frame of the course drawing (x from the destination towards START,
y up).  Racks are portal frames 0.14 (x) x 0.35 (y) m with the QR plate on the +x face.
Robot chassis is assumed 0.26 m wide, rack legs leave 0.31 m between their inner faces.
"""
import copy
import importlib.util
import json
import math
import os
import sys
import types

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PI_STACK = os.path.dirname(HERE)
GM_SRC = os.path.join(PI_STACK, 'src', 'game_manager')

FIELD = (3.02, 2.00)
DEST = (0.0, 0.8, 0.3, 1.7)
RACK_DX, RACK_DY = 0.14, 0.35
LEG = 0.02
LEG_X, LEG_Y = RACK_DX / 2 - LEG / 2, RACK_DY / 2 - LEG / 2      # leg centres
# from the 2026-11-18 CAR CAD (model-URDF/URDF/7503car): camera_optical_frame sits at
# base_link (0.1086, 0, 0.0795), base_link is 0.0522 m above the ground, and the optical
# axis is base_link +x with rpy (-90,0,-90) -> pitch 0, i.e. the camera looks level.
# Camera geometry from the CAR CAD (0.1086 m ahead, 0.1317 m up) and from the
# on-robot chessboard calibration of 2026-11-20 (fx 990, fy 983 at 640x480):
# the 640x480 stream really is 35.8 deg x 27.5 deg, NOT the 66 deg people
# assume for a Camera Module 3 -- camera_ros hands us a narrow crop.
PLATE_Z, CAM_Z, CAM_FWD, PITCH = 0.2325, 0.1317, 0.1086, 0.0
HFOV, QR_SIDE = 0.625, 0.05
VFOV_HALF = 0.240          # 27.5 deg vertical, half angle
FX = 320.0 / math.tan(HFOV / 2)
# Chassis half-extents from the 2026-11-18 CAR CAD: base_link mesh 200 x 138 mm, wheel
# mesh 64.88 mm dia x 35 mm wide, wheel joints at (+-0.082, +-0.0795) with the mesh
# centre pulled 2.5 mm inboard -> the outer skin is 229 x 189 mm.
CHASSIS_HX, CHASSIS_HY = 0.1144, 0.0945
# radius swept by an in-place spin: bare chassis vs carrying a 0.14 x 0.35 m rack
SPIN_R_EMPTY = math.hypot(CHASSIS_HX, CHASSIS_HY)           # 0.150 m
SPIN_R_LOADED = math.hypot(RACK_DY / 2, RACK_DX / 2)        # 0.189 m
# Nav2 planning footprint = measured robot (0.229 x 0.194 m) + 10 mm padding per side,
# i.e. the same numbers as src/robot_navigation/config/nav2_params.yaml.
FOOT_X, FOOT_Y = 0.1244, 0.1045
# How far the chassis centre must stay from a rack box when planning a route: one half
# width of the planning footprint, so a route that clears this cannot cut a rack corner.
PATH_INFLATE = 0.11            # 圆近似，只用来外扩候选绕行点
ROUTE_LOG = []                     # every planned leg (tools/dump_sim_route.py)
PATH_HX, PATH_HY = 0.1244, 0.1045   # 车体半宽半长（含每边 1 cm 安全边）
# Tracking margin added to every rack box when planning: the follower only keeps the
# polyline to ~0.035 m, so pure geometry grazed rack C once.  0.02 was the number that
# sent the bench to 4/4; 0.05 is what "the plate visibly does not brush the frame" needs.
PATH_PAD = 0.05
# An empty leg drives right up to a rack portal, so the node plans it with a wider pad
# (game_manager_node.plan: 0.06 when not carrying); mirror that here or the recorded
# script is planned looser than the plan the robot makes for itself.
PATH_PAD_EMPTY = 0.06
# The plate is 1 cm wider and 1 cm longer than the rack it carries (measured 0.15 x 0.36
# against the rack's 0.14 x 0.35), so a graph corner grown by exactly PATH_PAD leaves
# 5 mm less than the pad.  Growing the corner by pad + this keeps the *plate* exactly
# PATH_PAD away from a rack -- which is the number anyone measures on the bench.
NODE_MARGIN = 0.005
# The two plates the organisers put out themselves.  Both are ESTIMATES: the
# start post stands just outside the start zone, the END plate somewhere on the
# destination side.  Measure both (centre x/y and plate height) with
# docs/field_measurement_sheet.md section 4 and change these two lines.
START_PLATE = (2.50, 1.00)     # START post, QR faces +x, plate centre 0.15 m up
END_PLATE = (0.76, 1.66)       # END frame in the lower-left corner of the destination zone, QR faces +x
ROBOT_START = (2.88, 1.00, math.pi)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# ----------------------------------------------------------------------------- fake ROS
class AutoNS:
    def __init__(self, **kw):
        self.__dict__.update(kw)

    def __getattr__(self, name):
        if name.startswith('__'):
            raise AttributeError(name)
        v = AutoNS()
        self.__dict__[name] = v
        return v


def msg_class(**defaults):
    class Msg(AutoNS):
        def __init__(self, **kw):
            super().__init__(**copy.deepcopy(defaults))
            self.__dict__.update(kw)
    return Msg


class Duration:
    def __init__(self, seconds=0.0, nanoseconds=0):
        self.nanoseconds = int(seconds * 1e9) + int(nanoseconds)


class Time:
    def __init__(self, seconds=0, nanoseconds=0, clock_type=None):
        self.nanoseconds = int(seconds * 1e9) + int(nanoseconds)

    def __add__(self, d):
        return Time(nanoseconds=self.nanoseconds + d.nanoseconds)

    def __sub__(self, o):
        return Duration(nanoseconds=self.nanoseconds - o.nanoseconds)

    def __ge__(self, o):
        return self.nanoseconds >= o.nanoseconds

    def __lt__(self, o):
        return self.nanoseconds < o.nanoseconds

    def to_msg(self):
        return AutoNS(sec=self.nanoseconds // 10 ** 9, nanosec=self.nanoseconds % 10 ** 9)


class Future:
    def __init__(self):
        self._cbs, self._result, self.done = [], None, False

    def add_done_callback(self, cb):
        if self.done:
            cb(self)
        else:
            self._cbs.append(cb)

    def set_result(self, r):
        self._result, self.done = r, True
        for cb in self._cbs:
            cb(self)

    def result(self):
        return self._result


class Logger:
    def __init__(self, world):
        self.w = world

    def _log(self, level, msg):
        self.w.logs.append((self.w.t, level, msg))
        if self.w.verbose or level in ('WARN', 'ERROR'):
            print(f'    [{self.w.t:6.1f}s {level}] {msg}')

    def info(self, m, **k):
        self._log('INFO', m)

    def debug(self, m, **k):
        pass

    def warn(self, m, **k):
        self._log('WARN', m)

    warning = warn

    def error(self, m, **k):
        self._log('ERROR', m)


class Timer:
    def __init__(self, period, cb):
        self.period, self.cb, self.next = period, cb, 0.0


class Publisher:
    def __init__(self, world, topic):
        self.w, self.topic = world, topic

    def publish(self, msg):
        self.w.on_publish(self.topic, msg)


def install_stubs(world):
    def mod(name, **attrs):
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        sys.modules[name] = m
        return m

    class FakeNode:
        def __init__(self, name):
            world.params_declared = getattr(world, 'params_declared', {})
            self._params = {}
            self._logger = Logger(world)

        def declare_parameter(self, name, default=None):
            p = types.SimpleNamespace(value=world.params.get(name, default))
            self._params[name] = p
            return p

        def get_parameter(self, name):
            return self._params[name]

        def create_publisher(self, typ, topic, qos=10):
            return Publisher(world, topic)

        def create_subscription(self, typ, topic, cb, qos=10):
            world.subs.setdefault(topic, []).append(cb)

        def create_timer(self, period, cb):
            world.timers.append(Timer(period, cb))

        def get_clock(self):
            return world.clock

        def get_logger(self):
            return self._logger

        def destroy_node(self):
            pass

    class ActionClient:
        def __init__(self, node, typ, name):
            world.nav_client = self

        def wait_for_server(self, timeout_sec=0):
            return True

        def send_goal_async(self, goal):
            fut = Future()
            world.on_nav_goal(goal, fut)
            return fut

    class Buffer:
        def lookup_transform(self, target, source, t):
            if not world.tf_ok:
                raise RuntimeError('no tf')
            x, y, yaw = world.robot.x, world.robot.y, world.robot.yaw
            return AutoNS(transform=AutoNS(
                translation=AutoNS(x=x, y=y, z=0.0),
                rotation=AutoNS(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))))

    mod('rclpy', ok=lambda: True, init=lambda args=None: None, shutdown=lambda: None,
        spin=lambda n: None)
    mod('rclpy.action', ActionClient=ActionClient)
    mod('rclpy.clock', ClockType=types.SimpleNamespace(ROS_TIME=1, SYSTEM_TIME=0))
    mod('rclpy.duration', Duration=Duration)
    mod('rclpy.executors', ExternalShutdownException=type('ExternalShutdownException', (Exception,), {}))
    mod('rclpy.node', Node=FakeNode)
    mod('rclpy.time', Time=Time)
    mod('action_msgs', )
    mod('action_msgs.msg', GoalStatus=types.SimpleNamespace(STATUS_SUCCEEDED=4, STATUS_ABORTED=6,
                                                           STATUS_CANCELED=5))
    PWCS = msg_class()
    mod('geometry_msgs', )
    mod('geometry_msgs.msg', PoseStamped=msg_class(), PoseWithCovarianceStamped=type(
        'PWCS', (AutoNS,), {'__init__': lambda self: (AutoNS.__init__(self),
                                                     setattr(self, 'pose', AutoNS(covariance=[0.0] * 36)))[0]}),
        Twist=msg_class())
    mod('std_msgs', )
    mod('std_msgs.msg', String=msg_class(data=''), Int32=msg_class(data=0), Bool=msg_class(data=False))
    mod('nav2_msgs', )
    mod('nav2_msgs.action', NavigateToPose=types.SimpleNamespace(Goal=msg_class()))
    mod('tf2_ros', Buffer=Buffer, TransformListener=lambda buf, node: None)


# ----------------------------------------------------------------------------- the world
class Robot:
    def __init__(self):
        self.x, self.y, self.yaw = ROBOT_START
        self.v = self.w = self.vy = 0.0


class World:
    def __init__(self, true_racks, params, seed=0, qr_geometry=True, verbose=False,
                 chassis_hy=CHASSIS_HY, nav_fail_first=False, nav_fail_n=0,
                 lift_dead=False, speed_scale=1.0, blind=None, spin_ok=True):
        self.rng = np.random.default_rng(seed)
        self.params = params
        self.verbose = verbose
        self.t = 0.0
        self.clock = types.SimpleNamespace(now=lambda: Time(nanoseconds=int(self.t * 1e9)))
        self.logs, self.subs, self.timers = [], {}, []
        self.published = {}
        self.robot = Robot()
        self.tf_ok = True
        self.cmd = (0.0, 0.0, 0.0)
        self.racks = {k: {'x': v[0], 'y': v[1], 'yaw': 0.0} for k, v in true_racks.items()}
        self.attached = None
        self.rel_yaw = 0.0
        self.lifted = False
        self.fast = False
        self.qr_geometry = qr_geometry
        # (rack, 'front'|'rear') plates that are missing/damaged: forces a rear dock
        self.blind = set(blind or ())
        self.spin_states = ('SPIN_REAR', 'SPIN_BACK', 'SPIN_END')
        self.state = 'WAIT_START'
        self.chassis_hy = chassis_hy
        self.collisions = {'wall': 0, 'rack': 0}
        self.route_cuts = 0
        self.carried_hits = set()
        self.rel_xy = (0.0, 0.0)            # Nav2 goals where no rack-free route was found
        self.turns = 0
        self.spins = 0
        self.spin_sweeps = set()
        self.rear_docks = []
        self.handling = None            # rack on/under the plate right now
        self._in_col = {'wall': False, 'rack': False}
        self.pending_nav = None
        self.nav_fail_first = nav_fail_first
        self.nav_fail_n = nav_fail_n
        self.lift_dead = lift_dead
        self.speed_scale = speed_scale
        self.lift_ignored = 0
        self.done_reason = None
        self.last_qr_pub = {}
        self.next_qr_t = 0.0
        self.missed_grabs = 0
        self.scanned = []
        self.state = None

    # -------------------------------------------------------------- messaging
    def on_publish(self, topic, msg):
        self.published.setdefault(topic, []).append((self.t, msg))
        if topic == '/cmd_vel':
            self.cmd = (msg.linear.x, msg.linear.y, msg.angular.z)
            handover = ('DOCK_RACK', 'DOCK_SLOT', 'LIFT_UP', 'LIFT_DOWN',
                        'EXIT_SLOT', 'BACK_OUT')
            if (self.pending_nav is not None and self.state in handover
                    and (abs(self.cmd[0]) > 1e-3 or abs(self.cmd[1]) > 1e-3)):
                # the node is driving by hand: a running Nav2 leg would keep sweeping the
                # base (and turning it) while the dock tries to line up with the rack
                self.pending_nav = None
        elif topic == '/qr_fast_mode':
            self.fast = bool(msg.data)
        elif topic == '/lift_cmd':
            self.on_lift(msg.data)
        elif topic == '/game_state':
            self.state = msg.data
            if self.state in ('DOCK_RACK', 'DOCK_SLOT') and self.pending_nav is not None:
                # The node takes the wheel the moment it starts lining up with a rack;
                # Nav2 must stop driving, or the two of them fight over /cmd_vel.
                # The chassis does not turn to hand over: it keeps pointing -x all run.
                self.robot.v = self.robot.vy = self.robot.w = 0.0
                self.pending_nav = None
        elif topic == '/mission_result':
            self.done_reason = msg.data
        for cb in self.subs.get(topic, []):
            cb(msg)

    def deliver(self, topic, msg):
        for cb in self.subs.get(topic, []):
            cb(msg)

    # -------------------------------------------------------------- geometry helpers
    def rack_legs(self, k):
        r = self.racks[k]
        c, s = math.cos(r['yaw']), math.sin(r['yaw'])
        return [(r['x'] + c * sx * LEG_X - s * sy * LEG_Y, r['y'] + s * sx * LEG_X + c * sy * LEG_Y)
                for sx in (1, -1) for sy in (1, -1)]

    @staticmethod
    def rect_pts(x, y, yaw, hx, hy, n=14):
        pts = []
        for t in np.linspace(-1, 1, n):
            pts += [(hx, t * hy), (-hx, t * hy), (t * hx, hy), (t * hx, -hy)]
        c, s = math.cos(yaw), math.sin(yaw)
        return [(x + c * px - s * py, y + s * px + c * py) for px, py in pts]

    def planning_clearance(self, x, y, yaw):
        best = 1e9
        for px, py in self.rect_pts(x, y, yaw, FOOT_X, FOOT_Y, 30):
            best = min(best, px, FIELD[0] - px, py, FIELD[1] - py)
            for k, r in self.racks.items():
                if k == self.attached and self.lifted:
                    continue
                c, s = math.cos(r['yaw']), math.sin(r['yaw'])
                dx, dy = px - r['x'], py - r['y']
                lx, ly = c * dx + s * dy, -s * dx + c * dy
                ox, oy = max(abs(lx) - RACK_DX / 2, 0), max(abs(ly) - RACK_DY / 2, 0)
                if ox == 0 and oy == 0:
                    best = min(best, -0.01)
                else:
                    best = min(best, math.hypot(ox, oy))
        return best

    # -------------------------------------------------------------- lift / rack
    def on_lift(self, word):
        rb = self.robot
        if self.lift_dead:                     # servo unplugged / bridge not running
            self.lift_ignored += 1
            return
        # lift_bridge echoes the command; a dead bridge stays silent on purpose.
        # Ack first: the grab can fail for geometric reasons and still be "served".
        self.deliver('/lift_state', types.SimpleNamespace(data=word))
        if word == 'up' and self.attached is None:
            for k, r in self.racks.items():
                c, s = math.cos(r['yaw']), math.sin(r['yaw'])
                dx, dy = rb.x - r['x'], rb.y - r['y']
                along, lat = dx * c + dy * s, -dx * s + dy * c
                if abs(along) < 0.07 and abs(lat) < 0.05:
                    self.attached, self.rel_yaw, self.lifted = k, wrap(r['yaw'] - rb.yaw), True
                    self.rel_xy = (along, lat)      # where the rack sits on the forks
                    self.handling = k
                    return
            self.missed_grabs += 1
        elif word == 'down':
            # The rack stays where it was put; the robot is still standing in its portal
            # frame (legs 0.31 m apart, chassis 0.194 m wide), which is not a contact.
            self.handling, self.lifted, self.attached = self.attached, False, None

    def sync_rack(self):
        if self.attached and self.lifted:
            r, rb = self.racks[self.attached], self.robot
            c, s = math.cos(rb.yaw), math.sin(rb.yaw)
            ox, oy = self.rel_xy
            r['x'], r['y'] = rb.x + c * ox - s * oy, rb.y + s * ox + c * oy
            r['yaw'] = wrap(rb.yaw + self.rel_yaw)

    # -------------------------------------------------------------- path planning
    # Nav2 is modelled as a planner + a 0.22 m/s follower: the route is routed around the
    # racks (a real planner never drives through one) and the chassis is *swept* along it,
    # so a path that cuts a rack shows up in check_collisions() instead of being silently
    # teleported through.
    def _carried_frame(self):
        """Box that has to stay clear of the other racks: the load when carrying one."""
        if self.attached and self.lifted:
            return (RACK_DX / 2, RACK_DY / 2, self._carried_offset())
        return (PATH_HX, PATH_HY, (0.0, 0.0))

    def _carried_offset(self):
        c, s = math.cos(self.robot.yaw), math.sin(self.robot.yaw)
        ox, oy = self.rel_xy
        return (c * ox - s * oy, s * ox + c * oy)

    def _chassis_hits_rack(self, x, y, rack, pad=0.0, box=None):
        """Exact SAT test: axis-aligned chassis rectangle vs the rack's rectangle.

        The chassis keeps its heading for the whole leg (mecanum strafes sideways), so
        its footprint really is axis-aligned; a circle under-estimates the long side by
        1.5 cm and let the old planner clip rack corners.
        """
        c, s = math.cos(rack['yaw']), math.sin(rack['yaw'])
        dx, dy = rack['x'] - x, rack['y'] - y
        for ax, ay in ((1.0, 0.0), (0.0, 1.0), (c, s), (-s, c)):
            hx, hy = (PATH_HX, PATH_HY) if box is None else box[:2]
            r_chassis = hx * abs(ax) + hy * abs(ay)
            r_rack = ((RACK_DX / 2 + pad) * abs(c * ax + s * ay)
                      + (RACK_DY / 2 + pad) * abs(-s * ax + c * ay))
            if abs(dx * ax + dy * ay) > r_chassis + r_rack:
                return False
        return True

    def _blocked(self, x, y, inflate=None, skip=(), pad=0.0):
        hx, hy, (ox, oy) = self._carried_frame()
        # The walls are obstacles too, and motion.plan_route has always checked them.
        # This planner did not: with PATH_PAD 0.02 no path ever needed the wall margin,
        # but at 0.05 the only rack-free way past B ran at y = 1.94 and the load swept
        # 1 mm through the y = 2.00 wall -- a route the real node would have refused.
        if (x + ox - hx < pad or x + ox + hx > FIELD[0] - pad or
                y + oy - hy < pad or y + oy + hy > FIELD[1] - pad):
            return True
        # The rack on the plate rides with the robot, so it is never an obstacle for its
        # own escape route; game_manager_node._racks_for_route() drops it for the same
        # reason.  Keeping it here made the pickup pose sit inside its own no-go band and
        # the only accepted edge out of the rack was decided by a few millimetres of pad.
        skip = tuple(skip) + tuple([self.attached] if (self.attached and self.lifted) else [])
        for k, r in self.racks.items():
            if k in skip:
                continue
            if self._chassis_hits_rack(x + ox, y + oy, r, pad=pad, box=(hx, hy)):
                return True
        return False

    def _seg_clear(self, a, b, step=0.01, grace=0.22, skip=(), pad=None):
        """True if a straight leg keeps the chassis clear of every rack.

        The first `grace` metres are not checked: that is where the robot backs out of a
        rack it just lifted (it is *supposed* to be inside the footprint there).
        """
        if pad is None:
            pad = PATH_PAD
        L = math.dist(a, b)
        n = max(2, int(L / step) + 1)
        for i in range(n + 1):
            d = L * i / n
            if d < grace or L - d < 0.05:
                continue
            f = i / n
            if self._blocked(a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f,
                             skip=skip, pad=pad):
                return False
        return True

    def plan_route(self, x0, y0, x1, y1):
        """Shortest rack-free polyline: Dijkstra over the visibility graph of the racks.

        Nodes are the four corners of every rack "grown" by the box that actually moves --
        the load when a rack is on the plate, the chassis otherwise -- plus the pad plus
        NODE_MARGIN, plus the field corners.  With the base held at yaw 0/pi the grown
        shape really is an axis-aligned rectangle, so these corners are the exact vertices
        and the shortest path is a corner-to-corner polyline.  This is the same growth as
        motion.plan_route; growing by the chassis while carrying 0.35 m of rack put the
        corner nodes 4 cm inside the load's own no-go zone, and a fixed 5 cm growth pinned
        the plate at 4.5 cm no matter what the pad said.
        """
        carrying = bool(self.attached and self.lifted)
        pad = PATH_PAD if carrying else PATH_PAD_EMPTY
        if self._seg_clear((x0, y0), (x1, y1), pad=pad):
            return [(x0, y0), (x1, y1)]
        bhx, bhy, _ = self._carried_frame()
        mx, my = bhx + pad + NODE_MARGIN, bhy + pad + NODE_MARGIN
        nodes = [(x0, y0), (x1, y1)]
        for r in self.racks.values():
            for sx in (1, -1):
                for sy in (1, -1):
                    nodes.append((r['x'] + sx * (RACK_DX / 2 + mx),
                                  r['y'] + sy * (RACK_DY / 2 + my)))
        nodes += [(0.15, 0.15), (FIELD[0] - 0.15, 0.15),
                  (0.15, FIELD[1] - 0.15), (FIELD[0] - 0.15, FIELD[1] - 0.15)]

        cache = {}

        def clear(a, b):
            key = (round(a[0], 3), round(a[1], 3), round(b[0], 3), round(b[1], 3))
            if key not in cache:
                cache[key] = self._seg_clear(a, b, pad=pad)
            return cache[key]

        n = len(nodes)
        dist = [float('inf')] * n
        prev = [-1] * n
        dist[0] = 0.0
        done = [False] * n
        for _ in range(n):
            u = min((i for i in range(n) if not done[i]), key=lambda i: dist[i], default=-1)
            if u < 0 or dist[u] == float('inf'):
                break
            if u == 1:
                break
            done[u] = True
            for v in range(n):
                if done[v] or v == u:
                    continue
                w = math.dist(nodes[u], nodes[v])
                if dist[u] + w >= dist[v]:
                    continue
                if clear(nodes[u], nodes[v]):
                    dist[v] = dist[u] + w
                    prev[v] = u
        if dist[1] == float('inf'):
            self.route_cuts += 1
            return [(x0, y0), (x1, y1)]                    # give up: straight line, as before
        path = []
        i = 1
        while i != -1:
            path.append(nodes[i])
            i = prev[i]
        path.reverse()
        return path

    # -------------------------------------------------------------- Nav2
    def on_nav_goal(self, goal, fut):
        p = goal.pose.pose
        x, y = p.position.x, p.position.y
        yaw = 2 * math.atan2(p.orientation.z, p.orientation.w)
        rb = self.robot
        ok = self.planning_clearance(x, y, wrap(yaw)) >= 0.0
        if self.nav_fail_first:
            self.nav_fail_first = False
            ok = False
        elif self.nav_fail_n > 0:              # first N goals are refused, then recovery
            self.nav_fail_n -= 1
            ok = False
        route = self.plan_route(rb.x, rb.y, x, y)
        ROUTE_LOG.append({'goal': [round(x, 4), round(y, 4), round(wrap(yaw), 4)],
                          'start': [round(rb.x, 4), round(rb.y, 4)],
                          'route': [[round(px, 4), round(py, 4)] for px, py in route]})
        dist = sum(math.dist(route[i], route[i + 1]) for i in range(len(route) - 1))
        # mecanum: strafe to the goal, no turning. The only rotation is the in-place
        # spin to the requested heading (1.5 rad/s); zero for every pose in this
        # mission except a rear-side dock.
        rot = abs(wrap(yaw - rb.yaw))
        eta = dist / (0.22 * self.speed_scale) + rot / 1.5 + 0.5
        handle = AutoNS(accepted=True)
        self.handling = None
        res_fut = Future()
        handle.get_result_async = lambda: res_fut
        handle.cancel_goal_async = lambda: setattr(self, 'pending_nav', None)
        self.pending_nav = {'t0': self.t, 't_end': self.t + (eta if ok else 4.0),
                            'route': route, 'len': dist, 'yaw0': rb.yaw,
                            'goal': (x, y, wrap(yaw)), 'ok': ok, 'fut': res_fut,
                            'spin_at': self._roomiest(route)}
        fut.set_result(handle)

    def _roomiest(self, route):
        """Arc length along the route where the chassis has the most room to turn.

        Turning in place needs 0.33 m of clear circle (the 0.25 m chassis diagonal); next
        to a rack the closest approach pose has 0.11 m, so the turn has to move to the
        widest point of the leg instead of being tied to a fraction of the ETA.
        """
        best, best_d = 0.0, -1.0
        s = 0.0
        total = sum(math.dist(route[i], route[i + 1]) for i in range(len(route) - 1))
        for i in range(len(route) - 1):
            a, b = route[i], route[i + 1]
            seg = math.dist(a, b)
            n = max(1, int(seg / 0.05))
            for j in range(n + 1):
                f = j / n
                x, y = a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f
                d = min([math.dist((x, y), (r['x'], r['y'])) - 0.5 * RACK_DY
                         for r in self.racks.values()] +
                        [x, FIELD[0] - x, y, FIELD[1] - y])
                if d > best_d:
                    best, best_d = s + seg * f, d
            s += seg
        return min(max(best, 0.30), max(0.30, total - 0.45))

    def _follow_route(self, pn):
        """Put the chassis on the route for the fraction of the ETA that has elapsed."""
        f = 1.0 if pn['t_end'] <= pn['t0'] else (self.t - pn['t0']) / (pn['t_end'] - pn['t0'])
        f = max(0.0, min(1.0, f))
        route, rb = pn['route'], self.robot
        want = f * pn['len']
        done = 0.0
        for i in range(len(route) - 1):
            a, b = route[i], route[i + 1]
            seg = math.dist(a, b)
            if seg <= 1e-9:
                continue
            if done + seg >= want:
                r = (want - done) / seg
                rb.x, rb.y = a[0] + (b[0] - a[0]) * r, a[1] + (b[1] - a[1]) * r
                return                       # heading is never touched: pure translation
            done += seg
        rb.x, rb.y = route[-1]

    # -------------------------------------------------------------- QR camera
    def visible_plates(self):
        rb = self.robot
        cx = rb.x + CAM_FWD * math.cos(rb.yaw)
        cy = rb.y + CAM_FWD * math.sin(rb.yaw)
        plates = [('START', START_PLATE[0] + 0.03, START_PLATE[1], 0.15, 0.0),
                  ('END', END_PLATE[0] + 0.03, END_PLATE[1], 0.15, 0.0)]
        for k, r in self.racks.items():
            # Both faces of a rack carry the same plate (see the field photo), so a
            # robot that cannot read the front one can go round and read the back.
            d = RACK_DX / 2 + 0.004
            for sgn, face in ((1.0, 'front'), (-1.0, 'rear')):
                if (k, face) in self.blind:
                    continue
                nyaw = r['yaw'] if sgn > 0 else wrap(r['yaw'] + math.pi)
                plates.append((f'RACK{k}_4X6M',
                               r['x'] + sgn * d * math.cos(r['yaw']),
                               r['y'] + sgn * d * math.sin(r['yaw']),
                               PLATE_Z, nyaw))
        out = []
        for text, px, py, pz, nyaw in plates:
            dx, dy = px - cx, py - cy
            fwd_h = dx * math.cos(rb.yaw) + dy * math.sin(rb.yaw)
            left = -dx * math.sin(rb.yaw) + dy * math.cos(rb.yaw)
            if fwd_h < 0.12 or math.hypot(dx, dy) > 0.9:
                continue
            if abs(math.atan2(left, fwd_h)) > 0.40:
                continue
            # Pi Camera Module 3, 4:3 -> horizontal 66 deg, vertical 52 deg, i.e. the
            # plate leaves the top of the frame beyond 0.454 rad.  The gate keeps 77 %
            # of that: with the real camera (132 mm above the floor, looking level) a
            # 232 mm plate sits at 0.32 rad from our 0.30 m standoff, so the margin is
            # thin and the number is worth watching (see FIX_NOTES 17.2).
            elev = math.atan2(pz - CAM_Z, fwd_h) - PITCH
            if abs(elev) > VFOV_HALF:
                continue
            los = math.atan2(cy - py, cx - px)
            if abs(wrap(los - nyaw)) > math.radians(55):
                continue
            z = fwd_h * math.cos(PITCH) + (pz - CAM_Z) * math.sin(PITCH)
            if FX * QR_SIDE / max(z, 1e-3) < 30:
                continue
            out.append((text, fwd_h, left, pz - CAM_Z))
        return out

    def camera_step(self):
        if self.t < self.next_qr_t:
            return
        self.next_qr_t = self.t + (1 / 8.0 if self.fast else 1 / 3.0)
        for text, fwd, left, up in self.visible_plates():
            fwd_n = fwd + self.rng.normal(0, 0.006 + 0.01 * fwd)
            left_n = left + self.rng.normal(0, 0.004)
            if self.qr_geometry:
                det = {'text': text, 'fwd': fwd_n, 'left': left_n, 'up': up,
                       'bearing': math.atan2(left_n, fwd_n), 'size_px': 50.0,
                       'sec': int(self.t), 'nanosec': int((self.t % 1) * 1e9)}
                self.on_publish('/qr_detection', types.SimpleNamespace(data=json.dumps(det)))
            if text != self.last_qr_pub.get('text') or self.t - self.last_qr_pub.get('t', -9) > 2.0:
                self.last_qr_pub = {'text': text, 't': self.t}
                self.scanned.append((round(self.t, 1), text))
                self.on_publish('/qr_detected', types.SimpleNamespace(data=text))

    @staticmethod
    def _obb_dist(px, py, ox, oy, oyaw, hx, hy):
        """Distance from a point to an oriented rectangle (0 when inside)."""
        c, s_ = math.cos(oyaw), math.sin(oyaw)
        dx, dy = px - ox, py - oy
        lx = dx * c + dy * s_
        ly = -dx * s_ + dy * c
        return math.hypot(max(abs(lx) - hx, 0.0), max(abs(ly) - hy, 0.0))

    @staticmethod
    def _sat_rect(x1, y1, a1, hx1, hy1, x2, y2, a2, hx2, hy2):
        """Separating-axis test between two oriented rectangles."""
        dx, dy = x2 - x1, y2 - y1
        for a in (a1, a1 + math.pi / 2, a2, a2 + math.pi / 2):
            ax, ay = math.cos(a), math.sin(a)
            r1 = hx1 * abs(ax * math.cos(a1) + ay * math.sin(a1)) + \
                hy1 * abs(-ax * math.sin(a1) + ay * math.cos(a1))
            r2 = hx2 * abs(ax * math.cos(a2) + ay * math.sin(a2)) + \
                hy2 * abs(-ax * math.sin(a2) + ay * math.cos(a2))
            if abs(dx * ax + dy * ay) > r1 + r2:
                return False
        return True

    # -------------------------------------------------------------- physics
    def check_collisions(self):
        rb = self.robot
        pts = self.rect_pts(rb.x, rb.y, rb.yaw, CHASSIS_HX, self.chassis_hy)
        wall = any(not (0 <= px <= FIELD[0] and 0 <= py <= FIELD[1]) for px, py in pts)
        rack_hit = False
        for k in self.racks:
            if k == self.attached or k == self.handling:
                continue
            for lx, ly in self.rack_legs(k):
                if any(abs(px - lx) < LEG / 2 and abs(py - ly) < LEG / 2 for px, py in pts):
                    rack_hit = True
        if self.attached and self.lifted:
            # the load is 0.35 m wide: it sweeps racks the chassis alone would clear
            r = self.racks[self.attached]
            rp = self.rect_pts(r['x'], r['y'], r['yaw'], RACK_DX / 2, RACK_DY / 2)
            wall = wall or any(not (0 <= px <= FIELD[0] and 0 <= py <= FIELD[1]) for px, py in rp)
            for k in self.racks:
                if k == self.attached:
                    continue
                o = self.racks[k]
                if self._sat_rect(r['x'], r['y'], r['yaw'], RACK_DX / 2, RACK_DY / 2,
                                  o['x'], o['y'], o['yaw'], RACK_DX / 2, RACK_DY / 2):
                    rack_hit = True
                    self.carried_hits.add(k)
                    if self.verbose:
                        print(f'    [{self.t:6.1f}s SWEEP] rack {self.attached} touches {k}')
        if abs(rb.w) > 1e-3 and self.state in self.spin_states:
            # In-place spin: the swept disc must clear every other rack and the walls.
            rad = SPIN_R_LOADED if (self.attached and self.lifted) else SPIN_R_EMPTY
            if not (rad <= rb.x <= FIELD[0] - rad and rad <= rb.y <= FIELD[1] - rad):
                wall = True
            for k, o in self.racks.items():
                if k == self.attached:
                    continue
                if self._obb_dist(rb.x, rb.y, o['x'], o['y'], o['yaw'],
                                  RACK_DX / 2, RACK_DY / 2) < rad + 0.02:
                    rack_hit = True
                    self.spin_sweeps.add(k)
                    if self.verbose:
                        print(f'    [{self.t:6.1f}s SPIN SWEEP] turning into rack {k}')
        for key, hit in (('wall', wall), ('rack', rack_hit)):
            if hit and not self._in_col[key]:
                self.collisions[key] += 1
                if self.verbose:
                    print(f'    [{self.t:6.1f}s COLLISION] {key}')
            self._in_col[key] = hit

    def step(self, dt):
        rb = self.robot
        # chassis follows the last /cmd_vel with a first-order lag
        a = dt / (0.2 + dt)
        rb.v += a * (self.cmd[0] - rb.v)
        rb.vy += a * (self.cmd[1] - rb.vy)
        rb.w += a * (self.cmd[2] - rb.w)
        if self.pending_nav is None:
            c, s = math.cos(rb.yaw), math.sin(rb.yaw)
            rb.x += (rb.v * c - rb.vy * s) * dt
            rb.y += (rb.v * s + rb.vy * c) * dt
            if self.state in self.spin_states:
                self.spins += 1               # sanctioned: 180 deg on the rear pad
            elif abs(self.cmd[2]) > 1e-3:
                # counting the *command* (not the lagged rate) keeps the 0.2 s decay
                # after a legal spin from being reported as an illegal rotation
                self.turns += 1               # anywhere else is a modelling error
            rb.yaw = wrap(rb.yaw + rb.w * dt)
        self.t += dt
        pn = self.pending_nav
        if pn is not None and pn['ok'] and self.t < pn['t_end']:
            self._follow_route(pn)             # sweep along the planned route, not a teleport
        if pn is not None and self.t >= pn['t_end']:
            if pn['ok']:                       # arrived: position exact, heading untouched
                rb.x, rb.y = pn['goal'][0], pn['goal'][1]
                # Nav2 would rotate to the goal yaw; here the base only turns on the rear
                # pad (SPIN_REAR), so the heading is deliberately left alone.
            self.pending_nav = None
            if pn['ok']:
                gx, gy, gyaw = pn['goal']
                rb.x, rb.y = gx + self.rng.normal(0, 0.03), gy + self.rng.normal(0, 0.03)
                rb.v = rb.w = 0.0        # heading untouched: the base never rotates
                pn['fut'].set_result(AutoNS(status=4))
            else:
                pn['fut'].set_result(AutoNS(status=6))
        self.sync_rack()
        self.check_collisions()
        self.camera_step()
        for tm in self.timers:
            while self.t >= tm.next:
                tm.next += tm.period
                tm.cb()

    # -------------------------------------------------------------- results
    def racks_in_zone(self):
        out = []
        for k, r in self.racks.items():
            ok = (DEST[0] <= r['x'] - RACK_DX / 2 and r['x'] + RACK_DX / 2 <= DEST[1] and
                  DEST[2] <= r['y'] - RACK_DY / 2 and r['y'] + RACK_DY / 2 <= DEST[3])
            if ok and not (self.attached == k and self.lifted):
                out.append(k)
        return sorted(out)


# ----------------------------------------------------------------------------- running a game
def load_params(path):
    with open(path) as f:
        return yaml.safe_load(f)['game_manager']['ros__parameters']


def load_node_module(path, package_dir=None):
    """Import game_manager_node.py (new one as part of its package, old one standalone)."""
    if package_dir:
        sys.path.insert(0, package_dir)
        for name in [n for n in sys.modules if n == 'game_manager' or n.startswith('game_manager.')]:
            del sys.modules[name]
        return importlib.import_module('game_manager.game_manager_node')
    spec = importlib.util.spec_from_file_location('old_game_manager_node', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def run_game(node_module_loader, params, true_racks, seed=0, qr_geometry=True, verbose=False,
             max_time=260.0, chassis_hy=CHASSIS_HY, nav_fail_first=False, start_qr=True,
             nav_fail_n=0, lift_dead=False, speed_scale=1.0, blind=None):
    global PITCH
    PITCH = float(params.get('camera_pitch', PITCH))   # set by the mounting shim
    world = World(true_racks, params, seed, qr_geometry, verbose, chassis_hy, nav_fail_first,
                  nav_fail_n, lift_dead, speed_scale, blind)
    install_stubs(world)
    module = node_module_loader()
    gm = module.GameManager()
    world.gm = gm
    dt = 0.02
    started = False
    while world.t < max_time:
        if start_qr and not started and world.t > 1.0:
            started = True
        world.step(dt)
        if getattr(gm, '_state', None) == 'DONE':
            break
    return world, gm
