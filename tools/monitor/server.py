import gzip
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
from track_panel import Track, PAUSE, HOME, external, latest, history
from vision import inspect_frame, jpg
import re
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
    ahead = [y-.13 for x,y in points if abs(x)<.13 and y>.13 and .1<=math.hypot(x,y)<=15]
    update('front', round(min(ahead),3) if ahead else None)


def velocity(key, msg):
    v = [msg.twist.linear.x, msg.twist.angular.z]
    if all(map(math.isfinite, v)):
        update(key, v)


pictures = {}


def process(frame, source, stamp):
    global pictures
    judge.observe(frame)
    signal = lamp(frame)
    meta, view, masks = inspect_frame(frame, signal)
    pictures = {'/camera':jpg(frame), '/overlay':jpg(view), '/masks':jpg(masks)}
    update('vision', dict(meta,source=source,stamp=stamp))
    update('frame', True)


def camera():
    cap = None
    last = None
    next_check = 0.
    while True:
        try:
            now = monotonic()
            if now > next_check:
                race.busy = external()
                next_check = now+.4
            shared = PAUSE.exists() or race.busy or race.phase != 'idle'
            if shared or now-camera_requested>30:
                if cap is not None:
                    cap.release()
                    cap = None
                race.camera_free.set()
                if shared:
                    path = latest()
                    if path:
                        stamp=path.stat().st_mtime
                        if stamp!=last and time()-stamp<2.5:
                            frame=cv2.imread(str(path))
                            if frame is not None:
                                process(frame,'Скрипт · 1 Гц',stamp)
                                last=stamp
                sleep(.15)
                continue
            if cap is None:
                race.camera_free.clear()
                if PAUSE.exists() or race.phase!='idle':
                    continue
                cap=cv2.VideoCapture(0,cv2.CAP_V4L2)
                cap.set(cv2.CAP_PROP_FOURCC,cv2.VideoWriter_fourcc(*'MJPG'))
                cap.set(cv2.CAP_PROP_FRAME_WIDTH,640)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT,480)
                cap.set(cv2.CAP_PROP_BUFFERSIZE,1)
            ok,frame=cap.read()
            if not ok:
                cap.release()
                cap=None
                race.camera_free.set()
                sleep(.45)
                continue
            process(frame,'Камера',time())
            sleep(.095)
        except Exception as exc:
            print('camera:',exc,flush=True)
            if cap is not None:
                cap.release()
                cap=None
            race.camera_free.set()
            sleep(.4)


def log_line():
    try:
        d=json.loads((HOME/'track_live_status.json').read_text())
        if d.get('phase')!='RUNNING':
            return str(d.get('phase'))+' · '+str(d.get('reason') or d.get('message') or d.get('result') or '')
    except (OSError,ValueError):
        pass
    files=list(HOME.glob('track_full*.log'))+list(HOME.glob('track_web_run_*.log'))
    if not files:return ''
    p=max(files,key=lambda f:f.stat().st_mtime)
    with p.open('rb') as f:
        f.seek(max(0,p.stat().st_size-4096))
        lines=f.read().decode(errors='replace').splitlines()
    return (p.stem+' · '+lines[-1][:230]) if lines else ''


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
                     if k not in ('frame','laser') and now - t < (2 if k in ('status','vision') else 1)}
            fresh['race'] = judge.result
            fresh['control'] = race.state()
            fresh['log'] = log_line()
            fresh['scan_age'] = round(now-samples.get('scan',(now,None))[0],2)
            body, mime = json.dumps(fresh, allow_nan=False).encode(), 'application/json'
        elif path == '/history':
            body,mime=json.dumps(history()).encode(),'application/json'
        elif re.fullmatch(r'/archive/track_(?:full|web_run_)[\w-]+/f_[0-9.]+\.jpg',path):
            _,_,name,file=path.split('/')
            frame=cv2.imread(str(HOME/(name+'_frames')/file))
            if frame is None:return self.send_error(404)
            meta,view,_=inspect_frame(frame,lamp(frame))
            body,mime=jpg(view),'image/jpeg'
        elif path in ('/camera','/overlay','/masks'):
            camera_requested = monotonic()
            t,_ = samples.get('frame',(-10,None))
            body=pictures.get(path)
            if not body or monotonic()-t > (2 if race.busy or PAUSE.exists() else .7):
                return self.send_error(503)
            mime = 'image/jpeg'
        else:
            return self.send_error(404)
        packed=mime.startswith("application/json") and "gzip" in self.headers.get("Accept-Encoding","")
        if packed:body=gzip.compress(body,compresslevel=1)
        self.send_response(200)
        if packed:self.send_header("Content-Encoding","gzip")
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
    race = Track(node, samples)
    node.create_timer(.05, race.tick)
    node.create_timer(.1, lambda: judge.tick(samples, monotonic(), race.phase == 'running' or race.busy))
    server = ThreadingHTTPServer(('100.107.245.65', 8765), Handler)
    Thread(target=server.serve_forever, daemon=True).start()
    Thread(target=camera, daemon=True).start()
    rclpy.spin(node)
