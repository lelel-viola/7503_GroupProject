#!/usr/bin/env python3
"""Live camera view in a browser, for aiming the robot's camera at something.

The Pi is headless: while calibrating or lining up a QR plate you cannot see what
the camera sees. This serves an MJPEG stream so any browser on the same network
can watch it:

    python3 pi_stack/tools/camera_webview.py            # http://<pi>:8090/
    python3 pi_stack/tools/camera_webview.py --port 8091 --topic /camera/image_raw

Endpoints:
    /               page with the live stream
    /stream.mjpg    multipart MJPEG (what the page shows)
    /snap.jpg       single frame, useful from curl

Frames come straight from the ROS topic at whatever rate it publishes; the server
drops frames when the browser is slower than the camera, so it never backs up.
"""

import argparse
import io
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

PAGE = b"""<!doctype html>
<html><head><title>7503 camera</title>
<style>body{margin:0;background:#111;color:#ddd;font:14px system-ui,sans-serif}
img{display:block;max-width:100vw;max-height:92vh;margin:0 auto}
p{margin:6px 10px}</style></head>
<body><p>7503 camera - live (Ctrl-C on the Pi stops the server)</p>
<img src="/stream.mjpg" alt="stream"></body></html>"""


class Latest:
    def __init__(self):
        self.jpeg = None
        self.stamp = 0.0
        self.lock = threading.Lock()

    def put(self, jpeg):
        with self.lock:
            self.jpeg = jpeg
            self.stamp = time.time()

    def get(self):
        with self.lock:
            return self.jpeg, self.stamp


def make_handler(latest):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *args):
            pass

        def do_GET(self):
            if self.path in ('/', '/index.html'):
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Content-Length', str(len(PAGE)))
                self.end_headers()
                self.wfile.write(PAGE)
            elif self.path == '/snap.jpg':
                jpeg, _ = latest.get()
                if jpeg is None:
                    self.send_error(503, 'no frame yet')
                    return
                self.send_response(200)
                self.send_header('Content-Type', 'image/jpeg')
                self.send_header('Content-Length', str(len(jpeg)))
                self.end_headers()
                self.wfile.write(jpeg)
            elif self.path == '/stream.mjpg':
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.end_headers()
                last = 0.0
                try:
                    while True:
                        jpeg, stamp = latest.get()
                        if jpeg is None or stamp <= last:
                            time.sleep(0.01)
                            continue
                        last = stamp
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\n'
                                         b'Content-Length: ' + str(len(jpeg)).encode() + b'\r\n\r\n')
                        self.wfile.write(jpeg)
                        self.wfile.write(b'\r\n')
                except (BrokenPipeError, ConnectionResetError):
                    return
            else:
                self.send_error(404)

    return Handler


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--topic', default='/camera/image_raw')
    ap.add_argument('--port', type=int, default=8090)
    ap.add_argument('--host', default='0.0.0.0')
    ap.add_argument('--quality', type=int, default=70, help='JPEG quality (default 70)')
    ap.add_argument('--max-fps', type=float, default=5.0,
                    help='cap the encode rate (default 5); the Pi 5 browns out on a weak '
                         'supply when camera + encode + calibration all run at once')
    args = ap.parse_args()

    latest = Latest()
    bridge = CvBridge()

    rclpy.init()
    node = Node('camera_webview')
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                     history=HistoryPolicy.KEEP_LAST)

    min_period = 1.0 / args.max_fps if args.max_fps > 0 else 0.0
    last_encode = [0.0]

    def on_image(msg):
        now = time.time()
        if min_period and now - last_encode[0] < min_period:
            return
        last_encode[0] = now
        frame = bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, args.quality])
        if ok:
            latest.put(buf.tobytes())

    node.create_subscription(Image, args.topic, on_image, qos)

    server = ThreadingHTTPServer((args.host, args.port), make_handler(latest))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f'camera webview on http://{args.host}:{args.port}/  (topic {args.topic})', flush=True)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
