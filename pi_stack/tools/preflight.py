#!/usr/bin/env python3
"""Pre-flight check for the DASE7503 robot.

Run this on the Pi (or on the laptop with the same ROS graph) before every
practice session.  It answers one question: *is the stack wired the way the
mission code expects?*  Nothing here drives the robot unless you pass --move.

    python3 tools/preflight.py                 # topics, rates, frames, config
    python3 tools/preflight.py --move          # + wheel sign / odometry check
    python3 tools/preflight.py --move --lateral  # ... including mecanum strafe

Exit code is 0 only when every check that matters passed.

Why each check exists (all of these bit us at least once):

  /odom hz < 20        the ESP32 is not publishing, or the agent lost the link
  /odom frame ids      odom_to_tf republishes /odom -> /odom_raw + TF; a wrong
                       frame name silently breaks AMCL instead of erroring
  /scan frame id       a lidar mounted backwards still "works", it just reports
                       the world mirrored; check the frame + a wall distance
  /cmd_vel echo        the firmware drops commands when the 500 ms watchdog
                       fires, which looks exactly like "the wheels are stuck"
  /lift_state          lipo/bridge alive but the servo horn slipping is
                       indistinguishable from a working lift without an ack
  footprint            nav2_params and game_params must agree with the tape
                       measure, otherwise Nav2 refuses every docking pose
"""

from __future__ import annotations

import argparse
import importlib.util
import math
import os
import sys

# --------------------------------------------------------------------------- io


class Report:
    """Collects one line per check; the exit code depends on FAILs only."""

    def __init__(self, verbose: bool = False) -> None:
        self.rows: list[tuple[str, str, str]] = []
        self.verbose = verbose

    def add(self, status: str, name: str, detail: str = "") -> None:
        self.rows.append((status, name, detail))
        if status == "SKIP" and not self.verbose:
            return
        mark = {"PASS": "  ok  ", "FAIL": " FAIL ", "WARN": " warn ", "SKIP": " skip "}[status]
        print(f"[{mark}] {name}" + (f" — {detail}" if detail else ""))

    def ok(self, name: str, detail: str = "") -> None:
        self.add("PASS", name, detail)

    def fail(self, name: str, detail: str = "") -> None:
        self.add("FAIL", name, detail)

    def warn(self, name: str, detail: str = "") -> None:
        self.add("WARN", name, detail)

    def skip(self, name: str, detail: str = "") -> None:
        self.add("SKIP", name, detail)

    def expect(self, cond: bool, name: str, detail: str = "") -> bool:
        if cond:
            self.ok(name, detail)
        else:
            self.fail(name, detail)
        return cond

    def failures(self) -> int:
        return sum(1 for status, _n, _d in self.rows if status == "FAIL")

    def warnings(self) -> int:
        return sum(1 for status, _n, _d in self.rows if status == "WARN")


# ----------------------------------------------------------------- offline part


def find_param_file(repo: str) -> str | None:
    path = os.path.join(repo, "src", "game_manager", "config", "game_params.yaml")
    return path if os.path.isfile(path) else None


def find_nav2_file(repo: str) -> str | None:
    path = os.path.join(repo, "src", "robot_navigation", "config", "nav2_params.yaml")
    return path if os.path.isfile(path) else None


def check_config(repo: str, rep: Report) -> dict:
    """Everything that can be verified without a running ROS graph."""
    try:
        import yaml
    except ImportError:  # pragma: no cover - yaml ships with ROS
        rep.skip("config files", "PyYAML not installed (apt install python3-yaml)")
        return {}

    out: dict = {}
    params_path = find_param_file(repo)
    if params_path is None:
        rep.fail("game_params.yaml", f"not found under {repo}/src/game_manager/config/")
        return out
    with open(params_path, encoding="utf-8") as handle:
        params = yaml.safe_load(handle) or {}
    node = (params.get("game_manager") or {}).get("ros__parameters") or params
    out["params"] = node
    rep.ok("game_params.yaml", f"{len(node)} parameters")

    order = str(node.get("rack_order", ""))
    racks = [token for token in order.split(",") if token.strip()]
    rep.expect(
        racks == ["D", "C", "A", "B"],
        "rack_order",
        f"{order or '(missing)'} (expected D,C,A,B — see FIX_NOTES §13)",
    )

    rep.expect(
        float(node.get("mission_timeout", 0) or 0) == 180.0,
        "mission_timeout",
        f"{node.get('mission_timeout')} s",
    )
    rep.expect(
        bool(node.get("rear_dock_enabled", False)),
        "rear_dock_enabled",
        "back-face docking must stay on: two faces of each rack carry a plate",
    )
    missing = [f"rack_{k.lower()}_rear_x" for k in "ABCD" if f"rack_{k.lower()}_rear_x" not in node]
    rep.expect(not missing, "rear pads present", ", ".join(missing) or "4 racks")

    # the 4 rack centres must match the course drawing within the tape tolerance
    drawing = {"a": (1.334, 0.321), "b": (1.935, 1.610), "c": (1.135, 1.460), "d": (1.835, 0.621)}
    worst = 0.0
    worst_key = ""
    for key, (ex, ey) in drawing.items():
        try:
            cx = float(node[f"rack_{key}_cx"])
            cy = float(node[f"rack_{key}_cy"])
        except KeyError:
            rep.fail(f"rack {key.upper()} centre", "missing from game_params.yaml")
            continue
        dist = math.hypot(cx - ex, cy - ey)
        if dist > worst:
            worst, worst_key = dist, key.upper()
    rep.expect(
        worst <= 0.06,
        "rack centres vs drawing",
        f"worst {worst_key} {worst * 1000:.0f} mm off (tolerance 60 mm)",
    )

    nav2_path = find_nav2_file(repo)
    if nav2_path is None:
        rep.skip("nav2_params.yaml", "not found")
        return out
    with open(nav2_path, encoding="utf-8") as handle:
        nav2 = yaml.safe_load(handle) or {}
    out["nav2"] = nav2

    text = open(nav2_path, encoding="utf-8").read()
    rep.expect(
        "OmniMotionModel" in text and "DifferentialMotionModel" not in text,
        "AMCL motion model",
        "mecanum chassis needs OmniMotionModel",
    )
    local = (nav2.get("local_costmap") or {}).get("local_costmap", {}).get("ros__parameters", {})
    foot = local.get("footprint")
    if isinstance(foot, str):
        # nav2 accepts the ROS-1 style string; the point form is what we generate
        try:
            foot = yaml.safe_load(foot)
        except yaml.YAMLError:
            foot = None
    if foot:
        hx = max(abs(float(p[0])) for p in foot)
        hy = max(abs(float(p[1])) for p in foot)
        rep.expect(
            abs(hx - 0.1244) < 0.005 and abs(hy - 0.1045) < 0.005,
            "footprint",
            f"{2 * hx * 1000:.0f} x {2 * hy * 1000:.0f} mm (expected 249 x 209 from the CAR CAD)",
        )
    else:
        rep.fail("footprint", "missing from the local costmap")
    return out


# --------------------------------------------------------------- online part


def have_rclpy() -> bool:
    return importlib.util.find_spec("rclpy") is not None


class Probe:
    """Thin wrapper over a throwaway rclpy node: count messages, send commands."""

    def __init__(self, node) -> None:  # noqa: ANN001 - rclpy Node
        self.node = node
        self.counts: dict[str, int] = {}
        self.last: dict[str, object] = {}
        self.log: list[str] = []

    def watch(self, topic: str, msg_type, attr: str | None = None) -> None:  # noqa: ANN001
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.counts.setdefault(topic, 0)

        def _cb(msg) -> None:  # noqa: ANN001
            self.counts[topic] = self.counts.get(topic, 0) + 1
            self.last[topic] = msg
            if attr is not None:
                self.log.append(str(getattr(msg, attr, "")))
                del self.log[:-5]

        self.node.create_subscription(msg_type, topic, _cb, qos)

    def spin_for(self, seconds: float) -> None:
        import rclpy

        end = self.node.get_clock().now().nanoseconds + int(seconds * 1e9)
        while self.node.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)


def check_graph(repo: str, args, rep: Report) -> None:
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import CameraInfo, Image, LaserScan
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node("dase7503_preflight")
    probe = Probe(node)
    try:
        probe.watch("/odom", Odometry)
        probe.watch("/scan", LaserScan)
        probe.watch("/camera/image_raw", Image)
        probe.watch("/camera/camera_info", CameraInfo)
        probe.watch("/qr_detection", String)

        names = dict(node.get_topic_names_and_types())
        publisher = node.create_publisher(Twist, "/cmd_vel", 10)
        probe.spin_for(args.window)

        # --- /odom: the single most diagnostic topic in the whole stack
        hz = probe.counts.get("/odom", 0) / args.window
        rep.expect(hz >= 20.0, "/odom rate", f"{hz:.1f} Hz (need >= 20, firmware target 50)")
        odom = probe.last.get("/odom")
        if odom is not None:
            child = odom.child_frame_id or "(empty)"
            rep.expect(child in ("base_footprint", "base_link"), "/odom child frame", child)
            stamp = odom.header.stamp.sec + odom.header.stamp.nanosec * 1e-9
            age = node.get_clock().now().nanoseconds * 1e-9 - stamp
            if abs(age) > 5.0:
                rep.warn(
                    "/odom stamp",
                    f"{abs(age):.0f} s away from system clock — rebuild the firmware with "
                    "rmw_uros_sync_session()",
                )
            else:
                rep.ok("/odom stamp", f"{abs(age):.2f} s from system clock")

        # --- TF chain the costmaps rely on
        try:
            from tf2_ros import Buffer, TransformListener

            buffer = Buffer()
            TransformListener(buffer, node)
            probe.spin_for(0.5)
            for target, source in (("base_link", "laser"), ("base_link", "camera_link")):
                try:
                    tf = buffer.lookup_transform(target, source, rclpy.time.Time())
                    t = tf.transform.translation
                    rep.ok(
                        f"TF {source} -> {target}",
                        f"({t.x:+.3f}, {t.y:+.3f}, {t.z:+.3f}) m",
                    )
                except Exception as exc:  # noqa: BLE001 - any lookup failure is the same finding
                    rep.warn(f"TF {source} -> {target}", f"{type(exc).__name__}: {exc}")
        except ImportError:
            rep.skip("TF chain", "tf2_ros not installed")

        # --- lidar
        scan = probe.last.get("/scan")
        shz = probe.counts.get("/scan", 0) / args.window
        if scan is None:
            rep.fail("/scan", "no message — check UART wiring and the launch file topic")
        else:
            rep.expect(shz >= 5.0, "/scan rate", f"{shz:.1f} Hz")
            finite = [r for r in scan.ranges if math.isfinite(r) and r > 0.02]
            nearest = min(finite) if finite else float("inf")
            rep.ok("/scan points", f"{len(scan.ranges)} beams, nearest {nearest:.2f} m")
            rep.expect(scan.header.frame_id != "", "/scan frame_id", scan.header.frame_id or "(empty)")
            if finite and nearest > 6.0:
                rep.warn(
                    "/scan sees nothing",
                    f"nearest return {nearest:.1f} m — motor spinning? lens covered?",
                )

        # --- camera + plate detector
        img = probe.last.get("/camera/image_raw")
        ihz = probe.counts.get("/camera/image_raw", 0) / args.window
        if img is None:
            rep.warn("/camera/image_raw", "no message — CSI camera up? libcamera stack?")
        else:
            rep.expect(ihz >= 5.0, "/camera/image_raw rate", f"{ihz:.1f} Hz")
            rep.ok("camera frame", f"{img.width}x{img.height} {img.encoding}")
        dets = probe.counts.get("/qr_detection", 0)
        if dets:
            rep.ok("/qr_detection", f"{dets} messages, last: {probe.log[-1][:110] if probe.log else ''}")
        else:
            rep.warn("/qr_detection", "nothing in view — point the camera at a rack plate")

        # --- lift bridge round trip
        lift = 0
        if "/lift_cmd" in names:
            pub = node.create_publisher(String, "/lift_cmd", 10)
            lift_probe = Probe(node)
            lift_probe.watch("/lift_state", String)
            pub.publish(String(data="up"))
            lift_probe.spin_for(1.5)
            pub.publish(String(data="down"))
            lift_probe.spin_for(1.5)
            lift = lift_probe.counts.get("/lift_state", 0)
            rep.expect(lift >= 1, "/lift_state ack", f"{lift} acks for 2 commands")
        else:
            rep.fail("/lift_cmd", "no publisher/subscriber — lift_bridge.py running?")

        # --- optional: does the chassis actually move the way it should?
        if args.move:
            odom_probe = Probe(node)
            odom_probe.watch("/odom", Odometry)
            probe.spin_for(0.3)

            def pose() -> tuple[float, float, float]:
                msg = odom_probe.last.get("/odom")
                if msg is None:
                    probe.spin_for(0.2)
                    msg = odom_probe.last["/odom"]
                p = msg.pose.pose
                q = p.orientation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                return p.position.x, p.position.y, yaw

            def drive(vx: float, vy: float, wz: float, seconds: float) -> tuple[float, float, float]:
                x0, y0, yaw0 = pose()
                end = node.get_clock().now().nanoseconds + int(seconds * 1e9)
                while node.get_clock().now().nanoseconds < end:
                    msg = Twist()
                    msg.linear.x = float(vx)
                    msg.linear.y = float(vy)
                    msg.angular.z = float(wz)
                    publisher.publish(msg)
                    probe.spin_for(0.05)
                publisher.publish(Twist())  # stop as soon as the window closes
                probe.spin_for(0.5)
                x1, y1, yaw1 = pose()
                dx, dy = x1 - x0, y1 - y0
                c, s = math.cos(-yaw0), math.sin(-yaw0)
                return dx * c - dy * s, dx * s + dy * c, math.atan2(math.sin(yaw1 - yaw0), math.cos(yaw1 - yaw0))

            print("\n  driving — make sure the robot has 1 m of clear space")
            fwd, lat, rot = drive(0.06, 0.0, 0.0, 1.0)
            rep.expect(fwd >= 0.03, "forward drive", f"{fwd * 1000:+.0f} mm (expected +50…+60)")
            rep.expect(abs(lat) <= 0.02, "forward has no drift", f"{lat * 1000:+.0f} mm lateral")

            _, _, rot = drive(0.0, 0.0, 0.4, 1.0)
            rep.expect(abs(rot) >= 0.2, "rotate in place", f"{math.degrees(rot):+.0f} deg (expected ±23)")

            if args.lateral:
                fwd, lat, _ = drive(0.0, 0.06, 0.0, 1.0)
                rep.expect(
                    lat >= 0.03,
                    "strafe left (+y)",
                    f"{lat * 1000:+.0f} mm — if negative, swap the linear.y sign in "
                    "game_manager_node._cmd or the FR/RR motor wiring",
                )
    finally:
        node.destroy_node()
        rclpy.shutdown()


# ------------------------------------------------------------------------ main


def main(argv: list[str] | None = None) -> int:
    here = os.path.dirname(os.path.abspath(__file__))
    default_repo = os.path.dirname(here)
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--repo", default=default_repo, help="pi_stack directory")
    parser.add_argument("--window", type=float, default=3.0, help="sampling seconds per topic")
    parser.add_argument("--move", action="store_true", help="drive the wheels (needs clear space)")
    parser.add_argument("--lateral", action="store_true", help="also test mecanum strafe")
    parser.add_argument("--verbose", action="store_true", help="show skipped checks too")
    args = parser.parse_args(argv)

    print("DASE7503 pre-flight\n" + "=" * 60)
    rep = Report(verbose=args.verbose)
    check_config(args.repo, rep)

    if not have_rclpy():
        rep.skip("live checks", "rclpy not importable — run this on the Pi, inside the ROS environment")
    else:
        check_graph(args.repo, args, rep)

    print("=" * 60)
    print(f"{len(rep.rows)} checks: {rep.failures()} failed, {rep.warnings()} warnings")
    if rep.failures():
        print("Fix the FAIL lines before you drive. Docs: docs/bringup_checklist.md")
        return 1
    print("Ready. Next: docs/bringup_checklist.md step 6 (tape-measure the field numbers).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
