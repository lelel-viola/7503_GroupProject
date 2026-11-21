"""Pure motion helpers for docking with a rack (no ROS imports, easy to test).

Conventions: map frame, x forward / y left / yaw counter-clockwise, metres and radians.
Every controller returns ``(v, w, done)`` -- linear and angular velocity for base_link.
"""
import math
from dataclasses import dataclass


def wrap(angle):
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def clamp(value, low, high):
    return max(low, min(high, value))


@dataclass
class Pose2D:
    x: float
    y: float
    yaw: float


def robot_to_map(pose, fx, fy):
    """Point in the robot frame (x forward, y left) -> map frame."""
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    return pose.x + c * fx - s * fy, pose.y + s * fx + c * fy


def plate_in_map(pose, camera_forward, fwd, left):
    """Map position of a QR plate seen `fwd` m ahead / `left` m to the left of the camera."""
    return robot_to_map(pose, camera_forward + fwd, left)


def rack_centre_from_plate(plate_xy, plate_to_center, front_yaw, offset_y=0.0):
    """The QR plate sits on the rack's front face; the centre is behind it.

    ``offset_y`` is how far the code is displaced ALONG the front face (rack's long
    axis, body +y when facing the rack) from the rack's centre line.  On the real
    racks the plate is clipped to one end of the top board, not centred, so this is
    not zero; it defaults to 0 and is meant to be measured on site.
    """
    nx, ny = math.cos(front_yaw), math.sin(front_yaw)      # out of the front face
    tx, ty = -ny, nx                                       # along the face (rack +y)
    return (plate_xy[0] - plate_to_center * nx + offset_y * tx,
            plate_xy[1] - plate_to_center * ny + offset_y * ty)


def strafe_cmd(pose, target, heading, v_max=0.10, k=4.0, tol=0.015, vy_max=0.12):
    """Holonomic move to a point with the heading held.

    A mecanum base slides sideways; steering with omega instead would swing the chassis
    and cost a rotation the mission does not need (every pose in this mission faces -x).
    Returns (vx, vy, done) in the body frame.
    """
    ch, sh = math.cos(heading), math.sin(heading)
    dx, dy = target[0] - pose.x, target[1] - pose.y
    along = dx * ch + dy * sh          # forward error
    left = -dx * sh + dy * ch          # left error (body +y)
    if math.hypot(along, left) < tol:
        return 0.0, 0.0, True
    vx = clamp(k * along, -v_max, v_max)
    vy = clamp(k * left, -vy_max, vy_max)
    return vx, vy, False


def servo_cmd(bearing, fwd, stop_fwd, v_max=0.08, k_ang=2.0, w_max=0.6):
    """Visual servoing on a QR plate.

    bearing: angle to the plate, left positive [rad]; fwd: horizontal camera->plate distance [m].
    Steers to keep the plate centred, slows down when it is off-centre and near the stop range.
    """
    if fwd <= stop_fwd:
        return 0.0, 0.0, True
    w = clamp(k_ang * bearing, -w_max, w_max)
    centred = max(0.0, 1.0 - abs(bearing) / 0.45)
    v = min(v_max, 0.5 * (fwd - stop_fwd) + 0.03) * centred
    return v, w, False


def line_cmd(pose, c_xy, heading, s_goal, v_max=0.10, k_e=12.0, k_h=3.5, tol=0.01, w_max=0.8):
    """Follow the straight line through c_xy with direction `heading`.

    s = distance of the robot along the line, measured from c_xy (positive in the `heading`
    direction).  The robot drives forward if s < s_goal and reverses if s > s_goal, always
    keeping its body on `heading` (so backing out of a rack stays straight).
    """
    ch, sh = math.cos(heading), math.sin(heading)
    dx, dy = pose.x - c_xy[0], pose.y - c_xy[1]
    s = dx * ch + dy * sh
    e = -dx * sh + dy * ch                    # lateral error, left positive
    e_psi = wrap(pose.yaw - heading)
    ds = s_goal - s
    if abs(ds) < tol:
        return 0.0, 0.0, True
    v = clamp(1.5 * ds, -v_max, v_max)
    if abs(v) < 0.03:
        v = math.copysign(0.03, ds)
    w = clamp(-k_h * e_psi - math.copysign(1.0, v) * k_e * e, -w_max, w_max)
    return v, w, False

def strafe_line_cmd(pose, c_xy, heading, s_goal, v_max=0.10, k_e=12.0, k_s=1.5,
                    tol=0.01, vy_max=0.12):
    """Same as :func:`line_cmd` but the chassis never rotates.

    The mecanum base slides sideways to kill the lateral error instead of steering into
    the line, so ``w`` is always 0 and the camera keeps pointing `heading`.
    """
    ch, sh = math.cos(heading), math.sin(heading)
    dx, dy = pose.x - c_xy[0], pose.y - c_xy[1]
    s = dx * ch + dy * sh
    e = -dx * sh + dy * ch                    # lateral error, left positive
    ds = s_goal - s
    if abs(ds) < tol:
        return 0.0, 0.0, True
    vx = clamp(k_s * ds, -v_max, v_max)
    if abs(vx) < 0.03:
        vx = math.copysign(0.03, ds)
    vy = -clamp(k_e * e, -vy_max, vy_max)     # e is "robot sits left of the line" 
    return vx, vy, False


def strafe_servo(left, fwd, stop_fwd, v_max=0.08, k=3.0, vy_max=0.10, tol=0.02):
    """Visual servoing without rotating: slide the plate to the centre line.

    left: plate offset to the robot's left [m]; fwd: camera->plate distance [m].
    """
    if fwd <= stop_fwd and abs(left) < tol:
        return 0.0, 0.0, True
    vx = min(v_max, 0.5 * max(0.0, fwd - stop_fwd) + 0.03) if fwd > stop_fwd else 0.0
    vy = clamp(k * left, -vy_max, vy_max)     # plate on the right (left<0) -> vy<0 -> slide right
    if vx == 0.0 and abs(vy) < 0.02:
        return 0.0, 0.0, True
    return vx, vy, False


# ---------------------------------------------------------------- direct drive
# Bench mode bypasses Nav2 so the real robot moves exactly like the simulator:
# a heading-locked straight-line follower over a rack-free polyline.

def _rect_hits(x, y, yaw, cx, cy, ax, ay, hx, hy, pad=0.0):
    """True if a chassis box (hx, hy) at (x, y, yaw) overlaps an axis-aligned rack."""
    c, s = math.cos(yaw), math.sin(yaw)
    A = [(x + dx * c - dy * s, y + dx * s + dy * c)
         for dx, dy in ((hx, hy), (hx, -hy), (-hx, -hy), (-hx, hy))]
    B = [(cx + dx, cy + dy) for dx, dy in ((ax, ay), (ax, -ay), (-ax, -ay), (-ax, ay))]
    for poly in (A, B):
        for i in range(4):
            x1, y1 = poly[i]
            x2, y2 = poly[(i + 1) % 4]
            ex, ey = x2 - x1, y2 - y1
            n = math.hypot(ex, ey) or 1.0
            nx, ny = -ey / n, ex / n
            pa = [nx * px + ny * py for px, py in A]
            pb = [nx * px + ny * py for px, py in B]
            if min(pb) - max(pa) > pad or min(pa) - max(pb) > pad:
                return False          # a separating axis: the boxes are apart
    return True                       # no separating axis: they overlap


def seg_clear(a, b, racks, hx, hy, step=0.01, grace=0.22, pad=0.06, skip=(),
              extra=(), bounds=None):
    """True if the leg keeps every box clear of the racks (first `grace` m exempt).

    `pad` is the tracking margin: the follower only guarantees `tol` = 0.035 m
    on each waypoint, so 0.02 m of pure geometry was not enough (a bench run
    grazed rack C with a 0.000 m gap).

    `extra` holds additional boxes that ride along with the robot, as
    ``(offset_x, offset_y, half_x, half_y)`` in the world frame: the rack on the
    plate sweeps 0.35 m across and 0.14 m along, so it is checked separately.
    """
    L = math.hypot(b[0] - a[0], b[1] - a[1])
    n = max(2, int(L / step) + 1)
    for i in range(n + 1):
        d = L * i / n
        if d < grace:
            continue
        x = a[0] + (b[0] - a[0]) * i / n
        y = a[1] + (b[1] - a[1]) * i / n
        for bx, by, bxh, byh in ((0.0, 0.0, hx, hy),) + tuple(extra):
            if bounds is not None:
                r = max(bxh, byh) + pad
                if (x + bx < bounds[0] + r or x + bx > bounds[2] - r or
                        y + by < bounds[1] + r or y + by > bounds[3] - r):
                    return False
            for k, (cx, cy) in racks.items():
                if k in skip:
                    continue
                if _rect_hits(x + bx, y + by, 0.0, cx, cy, 0.07, 0.175,
                              bxh, byh, pad=pad):
                    return False
    return True


def plan_route(x0, y0, x1, y1, racks, hx, hy, field=(3.02, 2.00), skip=(),
               extra=(), pad=0.06, on_fallback=None, res=0.05):
    """Shortest collision-free polyline: A* on a 5 cm grid, then line-of-sight smoothing.

    The earlier visibility graph over "rack corners grown by the footprint" kept
    failing on this field: the 0.35 m plate leaves a 0.365 m gap next to C, so
    every grown corner sat inside a forbidden strip and the graph came back
    empty, which then fell back to a straight line through the rack.  A grid
    search has no such blind spot - and a smoothing pass gives back the long
    straight legs the simulator draws.
    """
    bounds = (0.0, 0.0, field[0], field[1])
    ex_x = max([hx] + [abs(o[0]) + o[2] for o in extra])
    ex_y = max([hy] + [abs(o[1]) + o[3] for o in extra])
    if seg_clear((x0, y0), (x1, y1), racks, hx, hy, skip=skip, extra=extra,
                 pad=pad, bounds=bounds):
        return [(x0, y0), (x1, y1)]

    nx, ny = int(field[0] / res) + 1, int(field[1] / res) + 1
    obstacles = [(cx, cy) for k, (cx, cy) in racks.items() if k not in skip]
    mx, my = ex_x + pad, ex_y + pad

    def free(ix, iy):
        x, y = ix * res, iy * res
        if x < mx or y < my or x > field[0] - mx or y > field[1] - my:
            return False
        for cx, cy in obstacles:
            if abs(x - cx) < 0.07 + mx and abs(y - cy) < 0.175 + my:
                return False
        return True

    def cell(x, y):
        return (min(nx - 1, max(0, int(round(x / res)))),
                min(ny - 1, max(0, int(round(y / res)))))

    start, goal = cell(x0, y0), cell(x1, y1)
    if not free(*goal):
        # the goal itself sits inside a grown obstacle (a dock pose next to its
        # own rack): allow the goal, the approach is handled by the docking code
        pass
    import heapq
    openq = [(0.0, start)]
    came, cost = {}, {start: 0.0}
    seen = set()
    while openq:
        _, cur = heapq.heappop(openq)
        if cur == goal:
            break
        if cur in seen:
            continue
        seen.add(cur)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                nxt = (cur[0] + dx, cur[1] + dy)
                if not (0 <= nxt[0] < nx and 0 <= nxt[1] < ny):
                    continue
                if nxt != goal and not free(*nxt):
                    continue
                step = math.hypot(dx, dy)
                nc = cost[cur] + step
                if nc < cost.get(nxt, 1e9):
                    cost[nxt] = nc
                    came[nxt] = cur
                    h = math.hypot(nxt[0] - goal[0], nxt[1] - goal[1])
                    heapq.heappush(openq, (nc + h, nxt))
    if goal not in came and goal != start:
        if on_fallback is not None:
            on_fallback(x0, y0, x1, y1)
        return [(x0, y0), (x1, y1)]
    cells = [goal]
    while cells[-1] != start:
        cells.append(came[cells[-1]])
    pts = [(x0, y0)] + [(c[0] * res, c[1] * res) for c in reversed(cells)][1:] 
    pts[-1] = (x1, y1)
    # drop the grid staircase: keep the furthest point still in line of sight
    out, i = [pts[0]], 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not seg_clear(pts[i], pts[j], racks, hx, hy, skip=skip,
                                          extra=extra, pad=pad, bounds=bounds,
                                          grace=0.0):
            j -= 1
        out.append(pts[j])
        i = j
    return out
