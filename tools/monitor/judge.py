"""Provisional, read-only course estimate. Coordinates are relative to the starting axle."""
import math
from pathlib import Path
import sys

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if (Path(__file__).parent / 'assets').is_dir():
    ROOT = Path(__file__).parent / 'assets'
sys.path.insert(0, str(ROOT / 'tools'))
sys.path.insert(0, str(ROOT / 'src/lane_controller'))
from score_trial import Trace, score
from lane_controller.observations import Perception, laser_points


class Run(Trace):
    def __init__(self):
        self.rows = []
        self.perception = Perception()
        self.start = None
        self.last = None
        self.invalid = None

    def add(self, t, pose, velocity, cmd, signal, laser):
        if not self.start:
            self.start = (t, *pose)
        t0, x0, y0, a = self.start
        dx, dy = pose[0]-x0, pose[1]-y0
        x = -1.42 + math.cos(a)*dx + math.sin(a)*dy
        y = -1.74 - math.sin(a)*dx + math.cos(a)*dy
        yaw = pose[2]-a
        if self.rows:
            prev = self.rows[-1]
            if t-t0-prev['t'] > .35 or math.hypot(x-prev['x'], y-prev['y']) > .11:
                self.invalid = 'Разрыв траектории EKF'
        if laser is not None and laser is not self.last:
            self.last = laser
            pts = laser_points(laser.ranges, laser.angle_min, laser.angle_increment,
                               laser.range_min, laser.range_max)
            if len(pts):
                self.perception.scan(pts, (x, y, yaw))
        scene = self.perception.scene
        self.rows.append(dict(t=t-t0, x=x, y=y, yaw=yaw, v=velocity[0], w=velocity[1],
                              cmd_v=cmd[0], cmd_w=cmd[1], light=signal,
                              gate='open' if scene.gate_open else 'closed'))

    def estimate(self):
        scene = self.perception.scene
        self.draw = dict(first=scene.first,
                         occupied={'left':'right','right':'left'}.get(scene.free))
        self.prepare()
        result = score(self)
        p = result['points']
        if not scene.first:
            for i in range(1, 4):
                p[f'block_{i}'] = None
        if not scene.free:
            for k in ('free_bay','parking','exit','stop_line','barrier','finish','final_stop'):
                p[k] = None
        if not self.perception.saw_flag:
            for k in ('stop_line','barrier','finish','final_stop'):
                p[k] = None
        lights = list(dict.fromkeys(self.light))
        if lights[:3] != ['red','yellow','green']:
            p['light'] = None
        if 'green' not in lights:
            for k in ('finish','final_stop'):
                p[k] = None
        if self.invalid:
            return dict(reason=self.invalid, points={}, score=None)
        return dict(points=p, score=sum(v or 0 for v in p.values()),
                    seconds=round(float(self.t[-1]), 1), issues=result['issues'])


def lamp(frame):
    # Candidate in the upper part of the image. Require a bright compact colour blob.
    hsv = cv2.cvtColor(frame[:frame.shape[0]*2//3], cv2.COLOR_BGR2HSV)
    h, s, v = cv2.split(hsv)
    found = []
    for name, hue in [('red',(h<9)|(h>170)), ('yellow',(h>=17)&(h<35)), ('green',(h>=43)&(h<89))]:
        mask = (hue & (s>115) & (v>185)).astype('uint8')
        for x,y,w,height,area in cv2.connectedComponentsWithStats(mask)[2][1:]:
            if 5 <= area <= 900 and .55 < w/height < 1.8 and area > .45*w*height:
                found.append((area,name,int(x+w/2),int(y+height/2)))
    return max(found)[1:] if found else None


class Judge:
    def __init__(self):
        self.run = None
        self.result = dict(reason='Ожидание старта', score=None, points={})
        self.last_score = -1
        self.colour = 'unknown'
        self.candidate = None
        self.votes = 0

    def observe(self, frame):
        if self.run is not None and self.colour != 'green':
            target = lamp(frame)
            self.votes = self.votes+1 if target == self.candidate else 1
            self.candidate = target
            if target and self.votes >= 2:
                self.colour = target[0]

    def tick(self, samples, now, driving=True):
        def read(k, seconds=.4):
            ts, value = samples.get(k, (-100, None))
            return value if now-ts < seconds else None
        status = read('status', 2)
        if not status:
            if self.run:
                self.run.invalid = 'Потерян статус Pixhawk'
            return
        if not driving or not status[1]:
            if self.run:
                if len(self.run.rows) >= 2:
                    self.result = dict(self.run.estimate(), done=True)
                self.run = None
            return
        if self.run is None:
            self.__init__()
            self.run = Run()
            self.result['reason'] = 'Ожидание позы и скорости EKF'
        pose, speed = read('pose'), read('speed')
        if pose is None or speed is None:
            if self.run.rows:
                self.run.invalid = 'Нет свежих данных EKF'
                self.result = dict(reason=self.run.invalid, score=None, points={})
            return
        self.run.add(now, pose, speed, read('cmd') or (0,0), self.colour, read('laser'))
        if now-self.run.start[0] > 300:
            self.run.invalid = 'Истёк лимит записи 300 с'
            self.run.rows.pop()
        if now-self.last_score >= 1 and len(self.run.rows) >= 2:
            self.result = self.run.estimate()
            self.last_score = now
