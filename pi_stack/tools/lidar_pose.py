"""Keep map->odom honest by matching the field walls every scan.

The mission trusts wheel odometry between QR sightings, and the wheels slip:
0.7 deg/m on a straight line is nothing, but a spin in place loses tens of
degrees and the chassis then drives into whatever is next to it.

The field is a 3.02 x 2.00 rectangle of straight partitions and the lidar is
front mounted with a 3.3 m reach, so the walls are visible from anywhere in
the field.  This node fits straight lines to each scan, assigns them to the
four walls with the current estimate as the prior, solves (x, y, yaw) and
folds the answer into map->odom.  Odometry still supplies the motion between
scans; the walls supply the absolute part.

Lines rather than raw points, because the field is full of racks, posts and
boxes: a 0.6 m line with 8 mm rms is a wall, a scattered beam is not.

  lidar_pose.py --print              # dry run, show the pose it believes
  lidar_pose.py --publish            # own map->odom
"""
import argparse
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformBroadcaster

# Only these mission states may move map->odom.  Everything else (docking,
# lifting, spinning, waiting) keeps the last good transform: the mission
# controller reads its own pose out of the same chain, so a correction in the
# middle of a manoeuvre re-aims every target and the chassis lurches.
DRIVE_STATES = ('DRIVE_TO_RACK', 'DRIVE_TO_DEST', 'DRIVE_TO_REAR_PAD')

R_MIN, R_MAX = 0.34, 3.30         # closer is the chassis, further is the next room
SEG_JUMP = 0.16                   # metres between neighbouring beams that breaks an arc
SEG_GAP = 3.0                     # degrees of missing beams that breaks an arc
LINE_RMS = 0.022
LINE_MIN_PTS = 24                 # points a *near* wall has to show
MIN_ARC_PTS = 5                   # anything shorter than this is not a surface
# A rack is 0.20 x 0.36 m, so its faces seen from anywhere show a chord of at
# most ~0.45 m.  At 0.32 m the solver happily called two rack faces the west and
# south barriers, solved both axes from those two lines, and put the robot at
# (0.4, 0.4) while it stood at (1.5, 0.5) -- the manager then failed to dock
# rack A on 2026-11-26 04:03.  Every real chord of a 2.0-3.0 m barrier is longer
# than this floor.
LINE_MIN_LEN = 0.32
KEEP_LINES = 5
# A surface may be a rack face, a rail on the floor or a piece of furniture.  The
# barriers are the only walls whose distance the odometry prior already knows to
# within a few decimetres, so a line is only allowed to vote if the wall it would
# be assigned to sits within this many metres of where the prior expects it.
# On 2026-11-26 04:03 two rack faces 0.38 m and 0.33 m away were called the west
# and south barriers -- the prior put the robot 1.5 m from both -- and the pair
# pinned both coordinates to (0.4, 0.4).  Those two lines are now skipped.
PRIOR_GATE = 0.60
# Total length an axis has to show before its coordinate is believed.  Two short
# lines can pin both coordinates exactly (two equations, two unknowns), which
# leaves nothing to check the answer against -- so check the support instead.
SUPPORT_MIN = 0.40


def min_pts(length):
    """Points a piece of wall has to carry, given how long it is.

    Beams spread out with range: this 450-beam head puts neighbours 6 cm apart at
    2 m and 9 cm at 3 m, so a 1.1 m piece of the far barrier only carries a dozen
    points.  Judging every piece by the 24-point rule meant for the near wall threw
    away whole far walls -- on 2026-11-26 03:38 a 1.09 m piece of the west barrier
    (rms 3 mm) was dropped for being two points short, and with it the only second
    line the solver had.  Demand no more than one point per 10 cm instead.
    """
    return max(MIN_ARC_PTS, min(LINE_MIN_PTS, int(length / 0.10)))
NORMAL_TOL = 22.0                 # degrees a line normal may disagree with a wall
GATE = 0.26                       # metres a line may sit off its wall
PRIOR_DEG = 30                    # yaw search around the prior
MAX_OFF_STEP = 0.30
MAX_OFF_DEG = 10.0
SMOOTH = 0.35
TIE_EPS = 1.0e-3                  # cost window where two poses are equally good
RESEED_AFTER = 12.0               # s without a fix before the anchor is dropped


def wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def wrapd(a):
    """Wrap an angle in degrees into (-180, 180]."""
    return (a + 180.0) % 360.0 - 180.0


def fit_line(seg):
    """Total least squares on a list of (x, y).  Returns (nx, ny, d, rms, length)."""
    n = len(seg)
    cx = sum(p[0] for p in seg) / n
    cy = sum(p[1] for p in seg) / n
    sxx = sum((p[0] - cx) ** 2 for p in seg)
    syy = sum((p[1] - cy) ** 2 for p in seg)
    sxy = sum((p[0] - cx) * (p[1] - cy) for p in seg)
    th = 0.5 * math.atan2(2 * sxy, sxx - syy)
    nx, ny = -math.sin(th), math.cos(th)
    d = nx * cx + ny * cy
    res = [abs(nx * p[0] + ny * p[1] - d) for p in seg]
    rms = math.sqrt(sum(r * r for r in res) / n)
    proj = [p[0] * math.cos(th) + p[1] * math.sin(th) for p in seg]
    length = max(proj) - min(proj)
    if d < 0.0:
        nx, ny, d = -nx, -ny, -d
    return nx, ny, d, rms, length


def best_split(seg, depth=0):
    nx, ny, d, rms, _length = fit_line(seg)
    if rms < LINE_RMS or len(seg) < 2 * LINE_MIN_PTS or depth > 6:
        return [seg]
    res = [abs(nx * p[0] + ny * p[1] - d) for p in seg]
    k = max(range(1, len(seg)), key=lambda i: sum(res[:i]) * (len(seg) - i)
            + sum(res[i:]) * i)
    return best_split(seg[:k], depth + 1) + best_split(seg[k:], depth + 1)


def segments(pts):
    """Straight runs in a scan, as dicts with a normal, offset, length and rms."""
    arcs, cur = [], []
    for p in pts:
        if not cur:
            cur = [p]
            continue
        prev = cur[-1]
        gap = abs(wrap(p[2] - prev[2]))
        jump = abs(math.hypot(p[0], p[1]) - math.hypot(prev[0], prev[1]))
        if jump > SEG_JUMP or gap > math.radians(SEG_GAP):
            arcs.append(cur)
            cur = [p]
        else:
            cur.append(p)
    if cur:
        arcs.append(cur)

    lines = []
    for arc in arcs:
        if len(arc) < MIN_ARC_PTS:
            continue
        for seg in best_split(arc):
            nx, ny, d, rms, length = fit_line(seg)
            if rms <= LINE_RMS and length >= LINE_MIN_LEN and len(seg) >= min_pts(length):
                lines.append({'n': (nx, ny), 'd': d, 'rms': rms,
                              'len': length, 'pts': len(seg)})
    lines.sort(key=lambda l: -l['len'])
    return lines[:KEEP_LINES]


class LidarPose(Node):
    def __init__(self, args):
        super().__init__('lidar_pose')
        self.args = args
        x0, y0 = args.x0, args.y0
        # the sensor always sits inside the rectangle and the fit orients every
        # line normal towards the surface, so the model has to use OUTWARD normals
        self.walls = [(-1.0, 0.0, -x0), (1.0, 0.0, x0 + args.w),
                      (0.0, -1.0, -y0), (0.0, 1.0, y0 + args.h)]
        self.wall_names = ['west x=%.2f' % x0, 'east x=%.2f' % (x0 + args.w),
                           'south y=%.2f' % y0, 'north y=%.2f' % (y0 + args.h)]
        self.last_pick = ()
        self._med_buf = []
        self._med_ang = None
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.bcast = TransformBroadcaster(self)
        self.off = None
        # set once the first two-axis fit has been adopted whole (see _on_scan)
        self.off_snapped = False
        # last heading this node believed, and the odometry yaw it came with: the
        # prior for the next frame is that heading plus the odometry delta, never
        # the drifted map->odom offset.  Seed it from the pad anchor so the very
        # first frame is not voted on with a heading nobody can vouch for.
        self.theta_last = (math.radians(args.off_yaw)
                           if getattr(args, 'off_yaw', None) is not None else None)
        self.odom_yaw_last = None
        # the anchor this node was started with, and when it last managed a fix.
        # Carrying the robot from the storage room to the pad leaves theta_last
        # and off pointing at the old room: every frame is then rejected as "the
        # lines do not agree on a corner" and nothing recovers until the process
        # is restarted (05:16 run).  After RESEED_AFTER seconds without a fix we
        # throw the stale state away and let the walls vote from the seed again.
        self.seed = None
        if (getattr(args, 'off_x', None) is not None
                and getattr(args, 'off_y', None) is not None
                and getattr(args, 'off_yaw', None) is not None):
            self.seed = (args.off_x, args.off_y, math.radians(args.off_yaw))
        self.fix_at = time.time()
        self.reseeds = 0
        self.fixes = 0
        self.rejects = 0
        self.skips = 0
        self.dropped = 0
        self.state = None
        self.state_at = 0.0
        self.used_walls = 0
        self.last_msg = ''
        self.last_print = 0.0
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos)
        self.create_subscription(String, '/game_state', self._on_state, 10)
        # Publish what the walls say, before it is folded into map->odom, so the
        # field map on the laptop can show the wheels' pose and this one together.
        self.pose_pub = self.create_publisher(PoseStamped, '/lidar_pose', 10)
        # and where the wheels alone would put it, anchored where the run started
        self.wheel_pub = self.create_publisher(PoseStamped, '/wheel_pose', 10)
        # how much of the pose the walls actually pinned down, for the page: one
        # axis means the other is pure dead reckoning and must not be trusted
        self.status_pub = self.create_publisher(String, '/lidar_status', 10)
        self.off_anchor = None
        self.get_logger().info(
            'matching scans against the %.2f x %.2f field walls; %s; %s'
            % (args.w, args.h,
               'publishing map->odom' if args.publish else 'dry run',
               'correcting only while driving' if args.gate
               else 'correcting in every state'))
        if args.publish:
            self.create_timer(0.1, self._publish)

    # ------------------------------------------------------------ transforms
    def _mount(self):
        try:
            tf = self.buf.lookup_transform('base_link', 'lidar', rclpy.time.Time())
        except Exception:
            return None
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if self.args.yaw_deg is not None:
            yaw = math.radians(self.args.yaw_deg)
        return (t.x, t.y, yaw)

    def _odom_pose(self):
        try:
            tf = self.buf.lookup_transform('odom', 'base_link', rclpy.time.Time())
        except Exception:
            return None
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return (t.x, t.y, yaw)

    def _compose(self, odom):
        c, s = math.cos(self.off[2]), math.sin(self.off[2])
        return (self.off[0] + c * odom[0] - s * odom[1],
                self.off[1] + s * odom[0] + c * odom[1],
                wrap(self.off[2] + odom[2]))

    def _prior(self, odom):
        """The map pose the solver starts from.

        ``--pin-yaw`` overrides the heading with a fixed value: the wheels know
        how far the body has turned, not where it points, so at the pad the
        heading is the pad yaw by definition and the odometry's two degrees of
        bias must not be copied into the map frame.

        Otherwise the heading prior is the last solved heading carried forward by
        the *change* in odometry yaw.  It must not be read off map->odom: once
        that transform is wrong by 30 deg every later quadrant vote is biased by
        the same 30 deg, and on 2026-11-26 02:57 a prior of -96 deg made the
        solver pick a heading 90 deg away from the frame it had just solved at
        the pad.  The wheel delta over a few seconds is small, the offset is not.
        """
        pose = self._compose(odom)
        if self.args.pin_yaw is not None:
            return (pose[0], pose[1], wrap(math.radians(self.args.pin_yaw)))
        if getattr(self, 'theta_last', None) is not None:
            dyaw = (0.0 if self.odom_yaw_last is None
                    else wrap(odom[2] - self.odom_yaw_last))
            return (pose[0], pose[1], wrap(self.theta_last + dyaw))
        return pose

    def _off_for(self, odom, pose):
        """The map->odom that would turn this odometry reading into this pose.

        The rotation here is the *offset's* heading, not the pose's: compose() is
        map = off + R(off_yaw) * odom, so undoing it needs R(pose_yaw - odom_yaw).
        Using R(pose_yaw) instead (which is what this did until 2026-11-26 03:10)
        returns an offset that misses its target by the odom heading -- 0.47 m on
        the parked frame at 03:07 -- and every consumer of map->odom, the game
        manager included, is then that far off while the log happily prints a pose
        that looks right.
        """
        phi = wrap(pose[2] - odom[2])
        c, s = math.cos(phi), math.sin(phi)
        return (pose[0] - (c * odom[0] - s * odom[1]),
                pose[1] - (s * odom[0] + c * odom[1]),
                phi)

    def _inside(self, pose):
        return (self.args.x0 - 0.10 <= pose[0] <= self.args.x0 + self.args.w + 0.10 and
                self.args.y0 - 0.10 <= pose[1] <= self.args.y0 + self.args.h + 0.10)

    # ---------------------------------------------------------------- solving
    def _solve_by_lines(self, lines, prior):
        """Heading from the line directions, translation from their offsets.

        The point-cost search starts from the odometry prior and can only walk a
        few degrees, so a robot whose nose is 30 deg off -- or a mount angle that
        is wrong by 6 -- lands in the wrong valley: on 2026-11-26 a frame taken
        with the nose at 146 deg solved to 158 deg, and 5 deg of heading was
        traded for 0.2 m of position against a floor rail.

        Here the lines vote for the field heading directly.  A line's normal in
        the chassis frame is n; in the field it must be parallel to a wall
        normal, so theta = phi_wall - angle(n) for one of the four wall normals.
        Length-weighted votes give theta without any prior, and the translation
        then follows from the same lines by least squares.  When only one axis
        is supported (two parallel barriers, the pad) the other axis keeps the
        prior, which is exactly what the pad anchor is for.
        """
        if len(lines) < 2:
            return None, 0
        wall_angles = [math.degrees(math.atan2(w[1], w[0])) for w in self.walls]
        votes = []
        for line in lines:
            nx, ny = line['n']
            base = math.degrees(math.atan2(ny, nx))
            for phi in wall_angles:
                votes.append((wrapd(phi - base), line['len']))
        votes.sort(key=lambda v: v[0])
        # weighted vote in 2 deg bins, keeping only bins near the prior heading
        best = None
        prior_deg = math.degrees(prior[2])
        for v, _w in votes:
            centre = wrapd(v)
            tot = sum(w for a, w in votes if abs(wrapd(a - centre)) <= 1.0)
            if tot <= 0.0:
                continue
            if abs(wrapd(centre - prior_deg)) > 70.0:
                continue
            # a rectangle gives the same vote for every quadrant, so equal
            # totals are broken by whichever heading is closest to the prior
            if best is None:
                best = (tot, centre)
            elif tot > best[0] + 1e-9:
                best = (tot, centre)
            elif abs(tot - best[0]) <= 1e-9 and (
                    abs(wrapd(centre - prior_deg)) < abs(wrapd(best[1] - prior_deg))):
                best = (tot, centre)
        if best is None:
            return None, 0
        members = [(wrapd(a - best[1]), w) for a, w in votes
                   if abs(wrapd(a - best[1])) <= 1.0]
        wsum = sum(w for _o, w in members)
        theta = math.radians(wrapd(best[1] + sum(o * w for o, w in members) / wsum))
        c, s = math.cos(theta), math.sin(theta)
        rows, rhs, wts, pick = [], [], [], []
        for line in lines:
            nx, ny = line['n']
            mx = c * nx - s * ny
            my = s * nx + c * ny
            ang = math.degrees(math.atan2(my, mx))
            # Two parallel barriers -- the south and north edges, when the robot
            # stands between them -- produce two lines with the *same* normal and
            # opposite signs, so picking the wall by normal angle alone sent both
            # of them to the same wall.  The pair then looked like a single wall,
            # one axis dropped out, and the free axis ran off with the wheels: at
            # 03:35 on 2026-11-26 the same stationary robot solved to y 0.93 and
            # y 2.07 ten seconds apart while standing 0.21 m from the south edge.
            # Break the tie by the offset each wall implies: the wall whose plane
            # would put the robot nearest to where the prior already has it.
            cand = [i for i in range(len(self.walls))
                    if abs(wrapd(ang - wall_angles[i])) <= NORMAL_TOL]
            if not cand:
                continue
            wi = min(cand, key=lambda i: abs(
                (self.walls[i][2] - line['d'])
                - (mx * prior[0] + my * prior[1])))
            off = abs((self.walls[wi][2] - line['d'])
                      - (mx * prior[0] + my * prior[1]))
            if off > PRIOR_GATE:
                # not one of the four barriers -- a rack face, a rail, furniture.
                if self.args.debug and time.time() - self.last_print > 2.0:
                    self.last_print = time.time()
                    self.get_logger().info(
                        'line %.2f m at %+.0f deg dropped: the nearest wall is '
                        '%.2f m off where the prior puts it'
                        % (line['len'], ang, off))
                continue
            rows.append([mx, my])
            rhs.append(self.walls[wi][2] - line['d'])
            wts.append(line['len'])
            pick.append(wi)
        if len(pick) < 2:
            return None, 0
        axes = {0 if wi < 2 else 1 for wi in pick}
        # Two lines give two equations, so a two-axis solve fits exactly and the
        # residual is always zero -- that is not evidence, it is bookkeeping.
        # What separates a barrier from a rack face is how much wall it shows:
        # demand SUPPORT_MIN metres on every axis that is about to be pinned.
        support = {0: 0.0, 1: 0.0}
        for wi, w in zip(pick, wts):
            support[0 if wi < 2 else 1] += w
        thin = [a for a in axes if support[a] < SUPPORT_MIN]
        if thin:
            self.dropped = getattr(self, 'dropped', 0) + 1
            if self.args.debug and time.time() - self.last_print > 2.0:
                self.last_print = time.time()
                self.get_logger().info(
                    'too little wall to believe: axis %s shows %.2f m, need %.2f m'
                    % ('/'.join(str(a) for a in sorted(thin)),
                       min(support[a] for a in thin), SUPPORT_MIN))
            return None, 0
        A = np.array(rows)
        b = np.array(rhs, dtype=float)
        W = np.array(wts)
        if len(axes) == 2:
            try:
                sol, *_ = np.linalg.lstsq(A * W[:, None], b * W, rcond=None)
            except np.linalg.LinAlgError:
                return None, 0
            pose = (float(sol[0]), float(sol[1]), theta)
        else:
            # one axis only: solve the supported coordinate, keep the prior on
            # the other one (at the pad this is "y from the barriers, x from the
            # mat", which is the whole point of anchoring on the pad)
            axis = 0 if next(iter(axes)) == 0 else 1
            # One wall fixes the coordinate across it and nothing else: its normal
            # pins the heading only up to which side of the rectangle we are on, so
            # a 2 deg normal error lands straight in the pose.  At 05:20 that put
            # the heading at -156 deg while the wheels said 178, and the answer
            # wandered 20 deg back and forth on a stationary robot.  Take the
            # heading from the odometry prior and let geometry set the one axis.
            theta = prior[2]
            num = sum(w * (b[i] - A[i][1 - axis] * prior[1 - axis])
                      for i, w in enumerate(W))
            den = sum(w * A[i][axis] for i, w in enumerate(W))
            if abs(den) < 1e-6:
                return None, 0
            val = num / den
            pose = (val, prior[1], theta) if axis == 0 else (prior[0], val, theta)
            # A pair of parallel walls says nothing about the coordinate along
            # them, and letting Gauss-Newton touch it sends that coordinate off
            # to wherever the damping stops -- on 2026-11-26 02:38 a one-axis
            # solve put x at 0.41 m when the robot was at 2.35 and the map jumped
            # half a metre mid-drive.  The least-squares answer on the supported
            # axis is already exact, so take it as it is.
            spread = max(b[i] for i in range(len(pick))) - min(b[i] for i in range(len(pick)))
            if spread < 0.40:
                return None, 0
            pose = (pose[0], pose[1], theta)
            if not self._inside(pose):
                return None, 0
            # A single-axis fix has to actually land on the walls it was assigned
            # to.  Two parallel surfaces 3.04 m apart are the long sides of this
            # field, not the 2.00 m short ones, so if the heading vote put them on
            # the wrong pair the residuals come out half a metre wide -- and then
            # the honest answer is "no fix", which lets _solve fall through to the
            # exhaustive hypothesis search instead of publishing a fantasy.
            worst = max(abs(A[i][0] * pose[0] + A[i][1] * pose[1] - b[i])
                        for i in range(len(pick)))
            if worst > 0.30:
                self.dropped += 1
                return None, 0
            self.last_pick = tuple(pick)
            self.theta_last = theta
            self.odom_yaw_last = getattr(self, 'odom_yaw_now', 0.0)
            self.line_fixes = getattr(self, 'line_fixes', 0) + 1
            if self.args.debug and time.time() - self.last_print > 2.0:
                self.last_print = time.time()
                self.get_logger().info(
                    'lines say %.2f, %.2f at %+.1f deg from %d lines on 1 axis '
                    '(the other one is held at %.2f, %.2f)'
                    % (pose[0], pose[1], math.degrees(pose[2]), len(pick),
                       prior[0], prior[1]))
            return pose, len(axes)
        caught = 0
        for i, wi in enumerate(pick):
            e = A[i][0] * pose[0] + A[i][1] * pose[1] - b[i]
            if abs(e) > self.args.line_gate:
                caught += 1
        pose = self._refine(lines, pose, tuple(pick), free_yaw=False)
        if not self._inside(pose):
            return None, 0
        prev = getattr(self, 'last_pose', None)
        if prev is not None and math.hypot(pose[0] - prev[0], pose[1] - prev[1]) > 0.45:
            # the chassis cannot have moved this far between two fixes: a bad
            # assignment is far more likely than a teleport.  But somebody picking
            # the robot up and putting it down again looks exactly like a teleport
            # and the walls are the only truth there is, so refuse for a while and
            # then believe the new answer.
            if getattr(self, 'jump_rejects', 0) < 20:
                self.jump_rejects = getattr(self, 'jump_rejects', 0) + 1
                self.dropped += 1
                return None, 0
            if not getattr(self, 'told_jump', False):
                self.told_jump = True
                self.get_logger().warning(
                    'the walls moved the robot %.2f m away from the last fix; the '
                    'old anchor is stale (carried?), so taking the new one'
                    % math.hypot(pose[0] - prev[0], pose[1] - prev[1]))
        self.jump_rejects = 0
        self.told_jump = False
        self.last_pose = pose
        self.last_pick = tuple(pick)
        self.theta_last = pose[2]
        self.odom_yaw_last = getattr(self, 'odom_yaw_now', 0.0)
        self.line_fixes = getattr(self, 'line_fixes', 0) + 1
        if self.args.debug and time.time() - self.last_print > 2.0:
            self.last_print = time.time()
            self.get_logger().info(
                'lines say %.2f, %.2f at %+.1f deg from %d lines on %d axis/axes '
                '(%d off by more than %.0f mm)'
                % (pose[0], pose[1], math.degrees(pose[2]), len(pick), len(axes),
                   caught, self.args.line_gate * 1000.0))
        return pose, len(axes)

    def _solve(self, lines, prior):
        """Assign lines to walls and solve (x, y, yaw); None when it is unclear."""
        if self.args.line_solve:
            pose, axes = self._solve_by_lines(lines, prior)
            if pose is not None:
                return pose, max(axes, 1)
        cands = []
        span = 0 if (self.args.fix_yaw or self.args.pin_yaw is not None) else PRIOR_DEG
        for deg in range(-span, span + 1, 3):
            th = wrap(prior[2] + math.radians(deg))
            c, s = math.cos(th), math.sin(th)
            options = []
            ok = True
            for line in lines:
                ang = math.atan2(line['n'][1], line['n'][0]) + th
                cand = [i for i, (nx, ny, _d) in enumerate(self.walls)
                        if abs(wrap(ang - math.atan2(ny, nx)))
                        <= math.radians(NORMAL_TOL)]
                if not cand:
                    ok = False
                    break
                options.append(cand)
            if not ok:
                continue
            for pick in _product(options):
                rows, rhs, wts = [], [], []
                for line, wi in zip(lines, pick):
                    nx, ny, d = self.walls[wi]
                    bx, by = line['n']
                    mx = c * bx - s * by
                    my = s * bx + c * by
                    rows.append([mx, my])
                    rhs.append(d - line['d'])
                    wts.append(line['len'])
                A = np.array(rows)
                b = np.array(rhs, dtype=float)
                W = np.array(wts)
                try:
                    sol, *_ = np.linalg.lstsq(A * W[:, None], b * W, rcond=None)
                except np.linalg.LinAlgError:
                    continue
                cand_pose = (float(sol[0]), float(sol[1]), th)
                if not self._inside(cand_pose):
                    continue
                cost = 0.0
                used = set()
                for line, wi in zip(lines, pick):
                    nx, ny, d = self.walls[wi]
                    e = nx * cand_pose[0] + ny * cand_pose[1] + line['d'] - d
                    if abs(e) > GATE:
                        cost += line['len'] * GATE * GATE
                        continue
                    cost += line['len'] * e * e
                    used.add(wi)
                if len(used) < 2:
                    cost += 10.0
                cands.append((cost, cand_pose, tuple(pick)))
        if not cands:
            return None, 0
        # A rectangular field with a mirrored scan is symmetric about its own
        # centre line: y and h - y both explain the walls perfectly, so the
        # cheapest candidate is a coin flip.  Keep every pose that is as good as
        # the best one and take the one nearest the odometry prior -- the wheels
        # are wrong by centimetres per scan, not by metres.
        floor = min(c[0] for c in cands)
        near = [c for c in cands if c[0] <= floor + TIE_EPS]
        best = min(near, key=lambda c: math.hypot(c[1][0] - prior[0],
                                                  c[1][1] - prior[1]))
        self.last_pick = best[2]
        fixed = self._refine(lines, best[1], best[2])
        # A rack beam, a floor mat edge or a cable tray is a straight line whose
        # normal is parallel to a wall, so the assignment above happily accepts
        # one.  On this field that cost 0.44 m: a pair of edges 2.00 m apart sat
        # 0.44 m inside the barriers and the fit reported it as a perfect pose.
        # Keep only the lines that really lie on the wall they were given, and
        # insist on at least one line per axis -- otherwise say nothing at all.
        gate = self.args.line_gate
        if gate > 0.0:
            keep = [(l, w) for l, w in zip(lines, best[2])
                    if abs(self.walls[w][0] * fixed[0] + self.walls[w][1] * fixed[1]
                           + l['d'] - self.walls[w][2]) <= gate]
            axes = {0 if w < 2 else 1 for _l, w in keep}
            if self.args.strict and (len(axes) < 2 or len(keep) < 2):
                self.dropped += 1
                return None, 0
            if 2 <= len(keep) < len(lines):
                fixed = self._refine([k[0] for k in keep], fixed,
                                     tuple(k[1] for k in keep))
        return fixed, len(set(best[2]))

    def _refine(self, lines, pose, pick, free_yaw=None):
        """Gauss-Newton on (x, y, yaw); yaw stays frozen when the walls are parallel.

        Two parallel walls pin the translation exactly and say nothing about the
        heading, so letting the solver move yaw there just walks the map frame
        around by ten or twenty degrees every scan.  free_yaw lets the caller
        overrule that guess: False holds yaw where the line vote put it.
        """
        x, y, th = pose
        angs = [math.atan2(self.walls[wi][1], self.walls[wi][0]) for wi in pick]
        spread = 0.0
        for a in angs:
            for b in angs:
                spread = max(spread, abs(wrap(a - b)))
        freeze = (self.args.fix_yaw or self.args.pin_yaw is not None
                  or len(angs) < 2
                  or spread < math.radians(25.0))
        if free_yaw is not None:
            freeze = not free_yaw
        for _ in range(6):
            c, s = math.cos(th), math.sin(th)
            rows, res = [], []
            for line, wi in zip(lines, pick):
                nx, ny, d = self.walls[wi]
                bx, by = line['n']
                mx = c * bx - s * by
                my = s * bx + c * by
                e = nx * x + ny * y + line['d'] - d
                de = [nx, ny, nx * (-s * bx - c * by) + ny * (c * bx - s * by)]
                w = math.sqrt(line['len'])
                if freeze:
                    rows.append([de[0] * w, de[1] * w])
                else:
                    rows.append([de[0] * w, de[1] * w, de[2] * w])
                res.append(e * w)
            A = np.array(rows)
            b = np.array(res, dtype=float)
            n = A.shape[1]
            try:
                step = np.linalg.solve(A.T @ A + np.eye(n) * 1e-6, -(A.T @ b))
            except np.linalg.LinAlgError:
                break
            x += max(-0.20, min(0.20, step[0]))
            y += max(-0.20, min(0.20, step[1]))
            if not freeze:
                th = wrap(th + max(-0.12, min(0.12, step[2])))
            if abs(step[0]) + abs(step[1]) < 1e-4 and (freeze or abs(step[2]) < 1e-5):
                break
        return (x, y, th)

    # ------------------------------------------------------------------ ticks
    def _on_state(self, msg):
        if msg.data != self.state:
            self.get_logger().info('mission state: %s (corrections %s)'
                                   % (msg.data,
                                      'on' if msg.data in DRIVE_STATES else 'paused'))
        self.state = msg.data
        self.state_at = time.time()

    def _may_correct(self):
        """True while the chassis is on a long, open leg of the mission."""
        if self.state is None:
            return True                  # nothing published yet: track freely
        # Never let a stale timestamp reopen the gate.  The manager only publishes
        # /game_state on transitions, so a long DOCK_RACK (15-40 s of standing still)
        # used to look "stale", corrections came back on, and map->odom jumped 0.3 m
        # underneath a docking manoeuvre.  The last state stands until a new one.
        return self.state in DRIVE_STATES

    def _on_scan(self, msg):
        mount = self._mount()
        if mount is None:
            return
        if self.off is None and not self._init_off():
            return
        odom = self._odom_pose()
        if odom is None:
            return
        if self.args.gate and not self._may_correct():
            # mid-manoeuvre: keep publishing the last good transform, learn nothing
            self.skips += 1
            # Re-send the SAME map->odom rather than returning silently.  A silent
            # return stopped the transform stream, the manager's buffer stopped
            # having a map->base_link, and 30 s into docking it aborted with
            # "no map -> base_link TF; docking aborted".  Frozen numbers, fresh
            # stamp: the chassis keeps following its own wheels, corrections off.
            self._publish()
            return
        if self.args.frames > 1:
            # A single sweep has 4-9 mm of range noise plus whatever walked past;
            # the per-beam median over the last few sweeps cuts both, and the car
            # is standing still whenever this matters.
            #
            # The driver does not always emit the same beam count (452 vs 455 on
            # this MS200), so the sweeps are binned onto one common angle grid by
            # nearest index instead of being stacked by position in the array.
            a0_new, inc_new = msg.angle_min, msg.angle_increment
            if self._med_ang is None:
                self._med_ang = (a0_new, inc_new, len(msg.ranges))
            a0_ref, inc_ref, n_ref = self._med_ang
            if inc_new <= 0.0:
                return
            want = np.round((a0_ref + np.arange(n_ref) * inc_ref - a0_new) / inc_new)
            want = want.astype(int)
            row = np.full(n_ref, np.nan)
            ok = (want >= 0) & (want < len(msg.ranges))
            raw = np.asarray(msg.ranges, dtype=float)
            row[ok] = raw[want[ok]]
            self._med_buf.append(row)
            if len(self._med_buf) > self.args.frames:
                self._med_buf.pop(0)
            if len(self._med_buf) < self.args.frames:
                return
            grid = np.vstack(self._med_buf)
            with np.errstate(all='ignore'):
                med = np.nanmedian(grid, axis=0)
            msg.angle_min = a0_ref
            msg.angle_increment = inc_ref
            msg.ranges = [float(v) if np.isfinite(v) else float('nan') for v in med]
        tx, ty, psi = mount
        c, s = math.cos(psi), math.sin(psi)
        pts = []
        inc = msg.angle_increment
        a0 = msg.angle_min
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or not (R_MIN <= r <= R_MAX):
                continue
            a = a0 + i * inc
            px = r * math.cos(a)
            py = r * math.sin(a)
            bx = c * px - s * py + tx
            by = s * px + c * py + ty
            if self.args.mirror:
                # the sensor hangs upside down, so its +y is the chassis -y.
                # Flipping the finished body-frame point (not the raw sensor
                # ray) is what makes the scan line up with the field: with the
                # flip inside the rotation the rows came out tilted 5 deg and
                # the fit jumped 2 m, so this order is the correct one.
                by = -by
            pts.append((bx, by, wrap(math.atan2(by - ty, bx - tx))))
        if self.args.mirror:
            pts.reverse()
        lines = segments(pts)
        if self.args.debug and time.time() - self.last_print > 2.0:
            self.last_print = time.time()
            self.get_logger().info('points %d, %d lines: %s' % (
                len(pts), len(lines),
                ', '.join('%.2fm/%+.0f deg/rms %.3f' % (
                    l['len'], math.degrees(math.atan2(l['n'][1], l['n'][0])),
                    l['rms']) for l in lines)))
        if len(lines) < 2:
            self.rejects += 1
            self._note('no fix: %d line%s in view, need 2 -- turn the robot until it '
                       'sees a second wall' % (len(lines), '' if len(lines) == 1 else 's'))
            return
        self.odom_yaw_now = odom[2]
        fixed, nwalls = self._solve(lines, self._prior(odom))
        if fixed is None:
            self.rejects += 1
            self._note('no fix: %d line%s but they do not agree on a corner'
                       % (len(lines), '' if len(lines) == 1 else 's'))
            if self.seed is not None and time.time() - self.fix_at > RESEED_AFTER:
                # Nothing has matched for a while: the heading/offset we carry are
                # from wherever the robot used to stand.  Drop them and let the
                # walls vote from the seed again instead of staying blind for ever.
                self.reseeds += 1
                self.theta_last = self.seed[2]
                self.odom_yaw_last = odom[2]
                self.off = self.seed
                self.off_anchor = self.seed
                self.off_snapped = False
                self.last_pose = None
                self.fix_at = time.time()
                self.get_logger().warn(
                    'no fix for %.0f s: dropping the stale anchor and re-seeding '
                    'from (%.2f, %.2f, %+.0f deg)' % (RESEED_AFTER, self.seed[0],
                                                      self.seed[1],
                                                      math.degrees(self.seed[2])))
            return
        self.fix_at = time.time()
        exact = self._off_for(odom, fixed)
        if not self.off_snapped and nwalls >= 2:
            # First two-axis fix after a (re)start: adopt it whole.  The seed is a
            # pad pose from some other run, and walking to the truth at SMOOTH per
            # sweep made map->odom crawl round by tens of degrees for minutes --
            # every consumer saw a frame that rotated under it.
            jump = math.hypot(exact[0] - self.off[0], exact[1] - self.off[1])
            turn = math.degrees(wrap(exact[2] - self.off[2]))
            self.off = exact
            self.off_snapped = True
            # The wheels-only arrow is drawn from off_anchor; keep it with the
            # adopted offset, otherwise it shows the drift accumulated since a
            # seed that belonged to a different run (4.16 m of nonsense on the map).
            self.off_anchor = exact
            self.get_logger().info(
                'first 2-axis fix: the seed was %.2f m / %+.0f deg off, adopting '
                'the fit whole instead of easing over' % (jump, turn))
        step = [exact[0] - self.off[0], exact[1] - self.off[1],
                wrap(exact[2] - self.off[2])]
        step[0] = max(-MAX_OFF_STEP, min(MAX_OFF_STEP, step[0]))
        step[1] = max(-MAX_OFF_STEP, min(MAX_OFF_STEP, step[1]))
        lim = math.radians(MAX_OFF_DEG)
        step[2] = max(-lim, min(lim, step[2]))
        self.off = (self.off[0] + step[0] * SMOOTH,
                    self.off[1] + step[1] * SMOOTH,
                    wrap(self.off[2] + step[2] * SMOOTH))
        self.fixes += 1
        self.used_walls = nwalls
        self.lines = lines
        self._publish_pose(fixed, odom)
        if time.time() - getattr(self, 'last_status', 0.0) > 0.5:
            self.last_status = time.time()
            note = ('%d wall%s, %s' % (nwalls, '' if nwalls == 1 else 's',
                                       'x and y pinned' if nwalls >= 2 else
                                       'one axis pinned, the other is dead reckoning'))
            self.status_pub.publish(String(data=note))
        if time.time() - self.last_print > 1.0:
            self.last_print = time.time()
            self.get_logger().info(
                'pose (%.2f, %.2f, %+.1f deg) from %d lines on %d walls '
                '(%.2f m of wall); map->odom (%.2f, %.2f, %+.1f deg)'
                % (fixed[0], fixed[1], math.degrees(fixed[2]), len(lines), nwalls,
                   sum(l['len'] for l in lines),
                   self.off[0], self.off[1], math.degrees(self.off[2])))
            pick = getattr(self, 'last_pick', ())
            for line, wi in zip(lines, pick):
                nx, ny, d = self.walls[wi]
                e = nx * fixed[0] + ny * fixed[1] + line['d'] - d
                self.get_logger().info(
                    '  line %.2f m at %+.0f deg -> wall %d %s, residual %+.3f m'
                    % (line['len'],
                       math.degrees(math.atan2(line['n'][1], line['n'][0])),
                       wi, self.wall_names[wi], e))

    def _init_off(self):
        try:
            tf = self.buf.lookup_transform('map', 'odom', rclpy.time.Time())
        except Exception:
            if self.args.off_x is None:
                return False
            self.off = (self.args.off_x, self.args.off_y,
                        math.radians(self.args.off_yaw))
            # freeze the anchor: this is where the wheels believe they started,
            # and /wheel_pose reports them drifting away from it
            self.off_anchor = self.off
            return True
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.off = (t.x, t.y, yaw)
        self.off_anchor = self.off
        return True

    def _publish_pose(self, fixed, odom=None):
        # The solved pose in the map frame, without the map->odom smoothing: this
        # is what the walls alone say, which is exactly what you want to compare
        # against the wheels.
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.position.x = float(fixed[0])
        msg.pose.position.y = float(fixed[1])
        msg.pose.position.z = 0.0
        msg.pose.orientation.z = math.sin(fixed[2] / 2.0)
        msg.pose.orientation.w = math.cos(fixed[2] / 2.0)
        self.pose_pub.publish(msg)
        if odom is not None and self.off_anchor is not None:
            # where the wheels alone would put the robot: the anchor offset this
            # node started from, never updated.  The gap to the message above is
            # the drift the walls are actually correcting -- map->odom cannot show
            # it, because it is rewritten from the same fix.
            c, s = math.cos(self.off_anchor[2]), math.sin(self.off_anchor[2])
            wheel = (self.off_anchor[0] + c * odom[0] - s * odom[1],
                     self.off_anchor[1] + s * odom[0] + c * odom[1],
                     wrap(self.off_anchor[2] + odom[2]))
            w = PoseStamped()
            w.header.stamp = msg.header.stamp
            w.header.frame_id = 'map'
            w.pose.position.x = float(wheel[0])
            w.pose.position.y = float(wheel[1])
            w.pose.orientation.z = math.sin(wheel[2] / 2.0)
            w.pose.orientation.w = math.cos(wheel[2] / 2.0)
            self.wheel_pub.publish(w)

    def _note(self, text):
        # Why there is no fix this sweep.  Without this the dashboard can only say
        # "no pose", which reads like the solver is not running -- and the answer is
        # usually "only one wall is in view", not "the solver is broken".
        if time.time() - getattr(self, 'last_note', 0.0) < 1.0:
            return
        self.last_note = time.time()
        self.status_pub.publish(String(data=text))

    def _publish(self):
        if self.off is None:
            return
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = 'map'
        tf.child_frame_id = 'odom'
        tf.transform.translation.x = self.off[0]
        tf.transform.translation.y = self.off[1]
        tf.transform.rotation.z = math.sin(self.off[2] / 2.0)
        tf.transform.rotation.w = math.cos(self.off[2] / 2.0)
        self.bcast.sendTransform(tf)


def _product(lists):
    """Cartesian product without importing itertools for one call."""
    out = [[]]
    for opts in lists:
        out = [prev + [o] for prev in out for o in opts]
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--off-x', type=float, default=None)
    ap.add_argument('--off-y', type=float, default=0.0)
    ap.add_argument('--off-yaw', type=float, default=0.0)
    ap.add_argument('--yaw-deg', type=float, default=None)
    ap.add_argument('--mirror', action='store_true')
    ap.add_argument('--fix-yaw', action='store_true')
    ap.add_argument('--pin-yaw', type=float, default=None,
                    help='hold the heading at this many degrees; solve x, y only')
    ap.add_argument('--line-gate', type=float, default=0.08,
                    help='drop lines this far off the wall they were assigned to')
    ap.add_argument('--frames', type=int, default=1,
                    help='median-filter this many sweeps before fitting; the car '
                         'must be standing still (default 1 = single sweep)')
    ap.add_argument('--line-solve', dest='line_solve', action='store_true',
                    default=True,
                    help='take the heading from the line directions before '
                         'anything else (default on)')
    ap.add_argument('--no-line-solve', dest='line_solve', action='store_false',
                    help='fall back to the point-cost search around the prior')
    ap.add_argument('--no-strict', dest='strict', action='store_false',
                    help='keep a pose even when only one axis is supported')
    ap.add_argument('--x0', type=float, default=0.0)
    ap.add_argument('--y0', type=float, default=0.0)
    ap.add_argument('--w', type=float, default=3.02)
    ap.add_argument('--h', type=float, default=2.00)
    ap.add_argument('--publish', action='store_true')
    ap.add_argument('--print', action='store_true')
    ap.add_argument('--debug', action='store_true')
    ap.add_argument('--no-gate', dest='gate', action='store_false',
                    help='correct in every mission state, not just while driving')
    ap.add_argument('--seconds', type=float, default=0.0)
    args = ap.parse_args()
    rclpy.init()
    node = LidarPose(args)
    if args.seconds > 0:
        t0 = time.time()
        try:
            while time.time() - t0 < args.seconds:
                rclpy.spin_once(node, timeout_sec=0.1)
        except (KeyboardInterrupt, ExternalShutdownException):
            # `timeout 9 ...` (or ctrl-c) tears the context down mid-spin; that is
            # how every probe ends, so print the counters instead of a traceback
            pass
        node.get_logger().info('fixes %d, rejected %d, paused %d, unsupported %d, '
                               'by lines %d'
                               % (node.fixes, node.rejects, node.skips, node.dropped,
                                  getattr(node, 'line_fixes', 0)))
    else:
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        node.get_logger().info('fixes %d, rejected %d, paused %d, unsupported %d, '
                               'by lines %d'
                               % (node.fixes, node.rejects, node.skips, node.dropped,
                                  getattr(node, 'line_fixes', 0)))
    node.destroy_node()
    try:
        rclpy.shutdown()
    except Exception:
        # `timeout` already tore the context down; nothing left to close
        pass


if __name__ == '__main__':
    main()
