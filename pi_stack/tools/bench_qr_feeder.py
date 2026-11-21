"""Bench crutch: publish the nearest rack's code so the mission advances without a camera."""
import json, math, time, urllib.request
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

RACKS = {'A': (1.334, 0.321, 'RACKA_4X6M'), 'B': (1.935, 1.610, 'RACKB_7K2P'),
         'C': (1.135, 1.460, 'RACKC_9Q1L'), 'D': (1.835, 0.621, 'RACKD_3W8N')}

class F(Node):
    def __init__(self):
        super().__init__('qr_feeder')
        self.pub = self.create_publisher(String, '/qr_detected', 10)
        self.create_timer(0.5, self.tick)

    def tick(self):
        try:
            with urllib.request.urlopen('http://127.0.0.1:8095/state.json', timeout=1) as fh:
                st = json.load(fh)
            x, y = st['pose'][0], st['pose'][1]
        except Exception:
            return
        best = min(RACKS.items(), key=lambda kv: math.hypot(kv[1][0] - x, kv[1][1] - y))
        code = best[1][2]
        if math.hypot(best[1][0] - x, best[1][1] - y) < 1.2:
            self.pub.publish(String(data=code))

rclpy.init(); n = F(); rclpy.spin(n)
