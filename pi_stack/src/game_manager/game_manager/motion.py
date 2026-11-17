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


def plate_in_map(pose, camera_forward, fwd, left, camera_left=0.0):
    """Map position of a QR plate seen `fwd` m ahead / `left` m to the left of the camera.

    camera_forward / camera_left : where the lens sits in the robot frame.  A camera
    mounted off the centreline biases every plate estimate by that offset, which is
    the same order as the 58 mm side clearance -> keep it as a parameter and measure it.
    """
    return robot_to_map(pose, camera_forward + fwd, camera_left + left)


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
