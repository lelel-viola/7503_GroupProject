#!/usr/bin/env python3
"""Say when the bench stack topics are alive.

The start script used to wait fixed seconds between launches, because starting a
node before its publishers exist leaves it silently deaf (Fast-DDS loses the
port race and then receives nothing).  Fixed sleeps are the wrong shape: a fast
machine waits for nothing and a slow one still starts too early.  This probe
watches the handful of topics that actually matter and prints one line per
first message plus a final "ready ..." line, so bash can gate on facts.

    python3 tools/ready_probe.py --need odom,scan --timeout 45
"""
import argparse
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--need', default='odom,scan',
                    help='comma separated: odom, raw, scan, state')
    ap.add_argument('--timeout', type=float, default=60.0)
    a = ap.parse_args()
    need = [s.strip() for s in a.need.split(',') if s.strip()]

    rclpy.init()
    node = rclpy.create_node('bench_ready_probe')
    seen = {}
    done = []
    t0 = time.time()

    def mark(name):
        if name in seen:
            return
        seen[name] = time.time() - t0
        print('seen %-6s %+5.1fs' % (name, seen[name]), flush=True)
        if all(n in seen for n in need):
            done.append(True)

    node.create_subscription(Odometry, '/odom', lambda m: mark('odom'), 10)
    node.create_subscription(Odometry, '/odom_raw', lambda m: mark('raw'), 10)
    node.create_subscription(LaserScan, '/scan', lambda m: mark('scan'),
                             qos_profile_sensor_data)
    node.create_subscription(String, '/game_state', lambda m: mark('state'), 10)

    while rclpy.ok() and not done:
        rclpy.spin_once(node, timeout_sec=0.2)
        if time.time() - t0 > a.timeout:
            break

    if done:
        print('ready ' + ' '.join(need), flush=True)
        rc = 0
    else:
        missing = [n for n in need if n not in seen]
        print('timeout, missing: ' + ','.join(missing), flush=True)
        rc = 3
    node.destroy_node()
    rclpy.shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())
