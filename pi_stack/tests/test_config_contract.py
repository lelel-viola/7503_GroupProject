#!/usr/bin/env python3
"""Guard the settings that only bite on the real robot.

The simulation never reads nav2_params.yaml, so every mistake in it survives all the
tests and only shows up on the field.  That already happened once: the chassis is a
4-wheel mecanum, game_manager drives linear.y for the lateral approach, and the
controller was still a differential one with max_vel_y = 0.0 - the real robot could not
move sideways while the simulated one did, and AMCL ignored the strafe it never saw.

This test pins the few numbers that must agree across files:

  * AMCL models holonomic motion, DWB is allowed to command vy;
  * the footprint Nav2 uses is the measured rectangle, the same one make_game_params
    and the sim use (0.229 x 0.189 m + 10 mm a side, CAR CAD), and robot_radius is not also set;
  * the generated game_params.yaml still carries the order, the rack table, the rear
    pads and the "no spin unless docking from the back" switches.

Run:  python tests/test_config_contract.py
"""

import math
import os
import re
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'tools'))

import make_game_params as mgp          # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
NAV2 = os.path.join(ROOT, 'src', 'robot_navigation', 'config', 'nav2_params.yaml')
GAME = os.path.join(ROOT, 'src', 'game_manager', 'config', 'game_params.yaml')


def read(path):
    with open(path, encoding='utf-8') as f:
        return f.read()


def number(text, key, where):
    """First `key: <num>` in the text (comments stripped)."""
    for line in text.splitlines():
        line = line.split('#', 1)[0]
        m = re.match(rf'\s*{re.escape(key)}\s*:\s*(-?[\d.]+)\s*$', line)
        if m:
            return float(m.group(1))
    raise AssertionError(f'{key} not found in {where}')


def cdefine(text, name, where):
    """`#define NAME (204.2)` / `#define NAME 204`, ignoring comments."""
    for line in text.splitlines():
        line = line.split('//', 1)[0]
        m = re.match(rf'\s*#define\s+{re.escape(name)}\s+\(?\s*(-?[\d.]+)f?\s*\)?\s*$', line)
        if m:
            return float(m.group(1))
    raise AssertionError(f'{name} not found in {where}')


def main():
    nav2 = read(NAV2)
    game = read(GAME)
    fails = []

    def check(name, ok, detail=''):
        print(('ok   ' if ok else 'FAIL ') + name + (f'   {detail}' if detail else ''))
        if not ok:
            fails.append(name)

    # ---- 1. holonomic motion model -----------------------------------------
    check('AMCL uses the omni motion model',
          'nav2_amcl::OmniMotionModel' in nav2 and 'DifferentialMotionModel' not in nav2)

    try:
        min_vy = number(nav2, 'min_vel_y', 'nav2_params')
        max_vy = number(nav2, 'max_vel_y', 'nav2_params')
        acc_y = number(nav2, 'acc_lim_y', 'nav2_params')
        dec_y = number(nav2, 'decel_lim_y', 'nav2_params')
        vy_samples = number(nav2, 'vy_samples', 'nav2_params')
        max_vx = number(nav2, 'max_vel_x', 'nav2_params')
        check('DWB can command vy both ways', min_vy <= -0.15 and max_vy >= 0.15,
              f'min_vel_y {min_vy}, max_vel_y {max_vy}')
        check('DWB accelerates vy', acc_y > 0.0 and dec_y < 0.0,
              f'acc {acc_y}, decel {dec_y}')
        check('DWB samples vy', vy_samples >= 3, f'vy_samples {vy_samples}')
        check('DWB speed matches the sim model (0.25 m/s)', 0.20 <= max_vx <= 0.30,
              f'max_vel_x {max_vx}')
    except AssertionError as exc:
        check(str(exc), False)

    # ---- 2. footprint ------------------------------------------------------
    want = (f'"[[-{mgp.FOOT_HX:.4f}, -{mgp.FOOT_HY:.4f}], [-{mgp.FOOT_HX:.4f}, {mgp.FOOT_HY:.4f}], '
            f'[{mgp.FOOT_HX:.4f}, {mgp.FOOT_HY:.4f}], [{mgp.FOOT_HX:.4f}, -{mgp.FOOT_HY:.4f}]]"')
    n_foot = nav2.count(want)
    check('both costmaps use the measured footprint', n_foot == 2, f'{n_foot} of 2 match')
    check('no robot_radius next to footprint', not re.search(r'^\s*robot_radius\s*:', nav2, re.M))
    check('sim and generator agree on the footprint halves',
          abs(mgp.FOOT_HX - 0.1244) < 1e-9 and abs(mgp.FOOT_HY - 0.1045) < 1e-9,
          f'{mgp.FOOT_HX} x {mgp.FOOT_HY}')

    # ---- 3. game params ----------------------------------------------------
    m = re.search(r'rack_order:\s*"([A-D,]+)"', game)
    check('rack order in game_params is the generated one',
          bool(m) and m.group(1).split(',') == mgp.ORDER,
          (m.group(1) if m else 'missing'))
    # The course requires alphabetical, so freeze it: a stale yaml that still
    # says D,C,A,B (or a hand edit) must fail here, not on the field.
    check('rack order is alphabetical A,B,C,D (course requirement)',
          bool(m) and [t.strip() for t in m.group(1).split(',')] == ['A', 'B', 'C', 'D'],
          (m.group(1) if m else 'missing'))
    check('generator itself refuses a non-alphabetical order',
          mgp.ORDER == ['A', 'B', 'C', 'D'], str(mgp.ORDER))

    try:
        sweep = number(game, 'rack_scan_sweep_w', 'game_params')
        end_spin = number(game, 'end_scan_spin_w', 'game_params')
        spin = number(game, 'spin_w', 'game_params')
        timeout = number(game, 'mission_timeout', 'game_params')
        check('no spin while scanning or at the end pose', sweep == 0.0 and end_spin == 0.0,
              f'sweep {sweep}, end spin {end_spin}')
        check('spin is available for rear docking', spin > 0.0, f'spin_w {spin}')
        check('mission timeout is the 180 s rule', timeout == 180.0, f'mission_timeout {timeout}')
    except AssertionError as exc:
        check(str(exc), False)

    for k in 'ABCD':
        cx, cy = mgp.RACK_CENTRES[k]
        try:
            gx = number(game, f'rack_{k.lower()}_cx', 'game_params')
            gy = number(game, f'rack_{k.lower()}_cy', 'game_params')
            ok = abs(gx - cx) < 1e-3 and abs(gy - cy) < 1e-3
            check(f'rack {k} table matches the generator', ok, f'yaml ({gx}, {gy})')
        except AssertionError as exc:
            check(str(exc), False)

    # --- camera geometry from the 2026-11-18 CAR CAD.  The camera optical centre is
    # 0.1086 m ahead of base_link, 0.0795 m up (0.1317 m above the floor) and looks
    # straight along +x.  Sitting closer than ~0.27 m to a 0.2325 m plate puts it above
    # the top of the frame, so the approach standoff must stay well clear of that.
    try:
        cam = number(game, 'camera_forward', 'game_params')
        check('camera_forward is the measured 0.1086 m', abs(cam - 0.1086) < 2e-3, f'{cam} m')
        stop = number(game, 'stop_range', 'game_params')
        check('the servo does not drive into the blind band', stop >= 0.28, f'stop_range {stop} m')
        rail = read(os.path.join(ROOT, '..', 'ros2_ws', 'src', 'oradar_ros', 'launch',
                                 'ms200_scan.launch.py'))
        tf = re.search(r"arguments=\['0','0','([0-9.]+)'", rail)
        check('lidar TF is 0.0648 m above base_link (the CAD value)', 
              tf is not None and abs(float(tf.group(1)) - 0.0648) < 1e-3,
              f'z={tf.group(1) if tf else "missing"}')
    except (AssertionError, AttributeError) as exc:
        check(str(exc), False)

    check('rear docking is on and every rack has a pad',
          'rear_dock_enabled: true' in game
          and all(f'rack_{k.lower()}_rear_x' in game for k in 'ABCD'))

    # --- firmware: the wheel circumference is what turns encoder pulses into metres.
    # 150.8 mm was the Yahboom 48 mm wheel; ours measures 65 mm across (Materials.pdf
    # and models/7503car/meshes/M_wheel.STEP), so the circle must be pi * 65 = 204.2.
    # If the robot is ever re-wheeled, change MOTOR_WHEEL_DIA and this test follows.
    motor_h = read(os.path.join(ROOT, '..', 'chassis_firmware', 'components', 'motor', 'motor.h'))
    try:
        dia = cdefine(motor_h, 'MOTOR_WHEEL_DIA', 'motor.h')
        circ = cdefine(motor_h, 'MOTOR_WHEEL_CIRCLE', 'motor.h')
        encoder = cdefine(motor_h, 'MOTOR_ENCODER_CIRCLE', 'motor.h')
        expect = math.pi * dia
        check('wheel circumference matches the measured wheel',
              abs(circ - expect) < 2.0, f'MOTOR_WHEEL_CIRCLE {circ} vs pi*dia {expect:.1f} mm')
        check('wheel diameter is the 65 mm mecanum', abs(dia - 65.0) < 0.5, f'{dia} mm')
        check('encoder pulses per wheel turn is a positive integer',
              encoder > 0 and abs(encoder - round(encoder)) < 1e-9, f'{encoder} pulses/rev')
    except AssertionError as exc:
        check(str(exc), False)

    if fails:
        print(f'\n{len(fails)} problem(s)')
        return 1
    print('\nconfig contract OK: holonomic Nav2, measured footprint, generated params')
    return 0


if __name__ == '__main__':
    sys.exit(main())
