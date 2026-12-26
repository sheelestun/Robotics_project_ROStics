"""NetBird sensor monitor. Operator-controlled lane following."""
import json
import logging
from logging.handlers import RotatingFileHandler
from time import time
import math
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Thread
from time import monotonic, sleep

import cv2
import rclpy
from judge import Judge, lamp
from lane_controller.detector import detect_lane
from race_control import Race
from ardupilot_msgs.msg import Status
from geometry_msgs.msg import TwistStamped, PoseStamped
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import LaserScan

log = logging.getLogger("bench")
log.setLevel(logging.INFO)
log.addHandler(RotatingFileHandler(Path(__file__).with_name("bench.jsonl"), maxBytes=8000000, backupCount=3))

judge = Judge()
samples = {}


def pose(msg):
    p, q = msg.pose.position, msg.pose.orientation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    if all(map(math.isfinite, (p.x,p.y,yaw))):
        update('pose', (p.x,p.y,yaw))
camera_requested = -10
page = Path(__file__).with_name('index.html').read_bytes()


def update(key, value):
    samples[key] = monotonic(), value
    if key in ("status", "speed", "cmd"):
        log.info(json.dumps([time(), monotonic(), key, value]))


def scan(msg):
    update('laser', msg)
    points = []
    for i, r in enumerate(msg.ranges):
        if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
            a = msg.angle_min + i * msg.angle_increment
            points.append([round(-r * math.sin(a), 3), round(-r * math.cos(a), 3)])
    update('scan', points)


def velocity(key, msg):
    v = [msg.twist.linear.x, msg.twist.angular.z]
    if all(map(math.isfinite, v)):
        update(key, v)


def camera():
    while True:
        sleep(.3)
        if monotonic() - camera_requested > 3:
            continue
        cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
        try:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            while monotonic() - camera_requested < 3 and cap.isOpened():
                ok, frame = cap.read()
                if not ok:
                    break
                judge.observe(frame)
                lane = detect_lane(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)).estimate
                update('lane', (lane.center_x-lane.target_x)/frame.shape[1] if lane.valid else None)
                signal = lamp(frame)
                update('red', bool(signal and signal[0] in ('red', 'yellow')))
                ok, data = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
                if ok:
                    update('frame', data.tobytes())
                sleep(.09)
        except cv2.error as exc:
            print(exc, flush=True)
        finally:
            cap.release()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_POST(self):
        origin = 'http://100.107.245.65:8765'
        if (self.client_address[0] != '100.107.134.113'
                or self.headers.get('Host') != origin[7:]
                or self.headers.get('Origin') != origin
                or self.headers.get('X-Operator') != 'panel'
                or self.headers.get('Content-Length', '0') != '0'
                or 'Transfer-Encoding' in self.headers):
            return self.send_error(403)
        if self.path not in ('/start','/stop','/pulse'):
            return self.send_error(404)
        if not race.request(self.path[1:], self.headers.get('X-Run')):
            return self.send_error(409)
        self.send_response(204)
        self.end_headers()

    def do_GET(self):
        global camera_requested
        if self.client_address[0] not in ('100.107.134.113', '100.107.245.65'):
            return self.send_error(403)
        if self.headers.get('Host', '').split(':')[0] not in ('100.107.245.65',):
            return self.send_error(403)
        if self.headers.get('Sec-Fetch-Site') == 'cross-site':
            return self.send_error(403)
        path = self.path.split('?')[0]
        if path == '/':
            body, mime = page, 'text/html; charset=utf-8'
        elif path == '/state':
            now = monotonic()
            fresh = {k: v for k, (t, v) in samples.copy().items()
                     if k not in ('frame','laser') and now - t < (3 if k == 'status' else 1)}
            fresh['race'] = judge.result
            fresh['control'] = race.state()
            body, mime = json.dumps(fresh, allow_nan=False).encode(), 'application/json'
        elif path == '/camera':
            camera_requested = monotonic()
            t, body = samples.get('frame', (-10, b''))
            if monotonic() - t > 1:
                return self.send_error(503)
            mime = 'image/jpeg'
        else:
            return self.send_error(404)
        self.send_response(200)
        self.send_header('Content-Type', mime)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('X-Frame-Options', 'DENY')
        self.end_headers()
        self.wfile.write(body)


if __name__ == '__main__':
    rclpy.init()
    node = rclpy.create_node('rosticks_monitor')
    node.create_subscription(LaserScan, '/scan', scan, qos)
    node.create_subscription(Status, '/ap/status',
                             lambda m: update('status', [m.mode, m.armed, list(m.failsafe)]), qos)
    for key, topic in [('cmd', '/ap/cmd_vel'), ('speed', '/ap/twist/filtered')]:
        node.create_subscription(TwistStamped, topic, lambda m, k=key: velocity(k, m), qos)
    node.create_subscription(PoseStamped, '/ap/pose/filtered', pose, qos)
    race = Race(node, samples)
    node.create_timer(.05, race.tick)
    node.create_timer(.1, lambda: judge.tick(samples, monotonic(), race.phase == 'running'))
    server = ThreadingHTTPServer(('100.107.245.65', 8765), Handler)
    Thread(target=server.serve_forever, daemon=True).start()
    Thread(target=camera, daemon=True).start()
    rclpy.spin(node)
