"""Centre lines for the final 2026 banner, in metres in its printed frame.

The reference point of the differential drive is the leading axle. The start
pose is fixed by autorace_2026.launch.py. Neither draw is part of the map.
"""
from math import atan2, cos, pi, sin, sqrt

import numpy as np


START = (-1.42, -1.74)
BAY_X = {'left': -1.22, 'right': -0.68}
BLOCK_X = (-0.19, -0.68, -1.17)
BLOCK_Y = {'left': 1.532, 'right': 1.908}
BRAKE = (1.30, -1.74)
PARK_ROAD_Y = 0.04
PARK_Y = 0.87
GATE_STOP = (-0.465, -0.88)
FINISH = (-1.17, -1.74)


def arc(x, y, radius, start, end):
    """Sample a circular bend at about 4 cm intervals."""
    intervals = int(abs(end - start) * radius / 0.04) + 1
    return [(x + radius * cos(a), y + radius * sin(a))
            for a in np.linspace(start, end, intervals + 1)]


def approach():
    # The east straight runs over both bumps. The three reverse curves
    # between x=1.46 and x=0.2 have a fixed layout on the printed banner.
    points = [BRAKE, *arc(1.48, -1.12, 0.62, -pi / 2, 0),
              *arc(1.50, 1.12, 0.60, 0, pi / 2)]
    for x in np.linspace(1.46, 0.22, 65):
        # Shift towards the middle of the narrowing and back to the west lane.
        y = 1.72 - 0.365 * (1.0 + cos(2 * pi * (x - 0.84) / 1.24)) / 2
        points.append((x, y))
    return points


def roadworks(first):
    """Pass the first block on its free side, then alternate twice."""
    sign = {'left': 1, 'right': -1}[first]
    points = []
    # The peak is 1 cm beyond each block, leaving room for the trailing
    # caster. Cosine interpolation gives a straight heading at each peak.
    peaks = [0.22, *(x - 0.01 for x in BLOCK_X), -1.57]
    offsets = (0, 0.138, -0.138, 0.138, 0)
    for i, (start, end) in enumerate(zip(peaks, peaks[1:])):
        for t in np.linspace(0, 1, 36, endpoint=False):
            x = start + (end - start) * t
            offset = offsets[i] + (offsets[i+1] - offsets[i]) * (1 - cos(pi * t)) / 2
            points.append((x, 1.72 + sign * offset))
    points.append((peaks[-1], 1.72))
    points.extend(arc(-1.60, 1.20, 0.52, pi / 2, pi))
    points.extend(arc(-1.60, 0.56, 0.52, pi, 1.5 * pi))
    return points


def to_barrier(bay):
    return [(BAY_X[bay], PARK_ROAD_Y), *arc(0.66, -0.42, 0.46, pi / 2, -pi / 2),
            GATE_STOP]


def home_straight():
    return [GATE_STOP, *arc(-1.69, -1.31, 0.43, pi / 2, 1.5 * pi), FINISH]


def angle_error(target, actual):
    return atan2(sin(target - actual), cos(target - actual))


class Path:
    """Follow a polyline with a rolling pursuit target and a braking envelope."""

    def __init__(self, points):
        self.xy = np.asarray(points, dtype=float)
        self.delta = np.diff(self.xy, axis=0)
        self.length = np.linalg.norm(self.delta, axis=1)
        if np.any(self.length < 1e-6):
            raise ValueError('Consecutive waypoints must differ')
        self.s = np.r_[0.0, np.cumsum(self.length)]
        self.progress = 0.0

    def _project(self, x, y):
        dx = (x, y) - self.xy[:-1]
        fraction = np.clip(np.sum(dx * self.delta, axis=1) / self.length**2, 0, 1)
        error = dx - fraction[:, None] * self.delta
        closest = int(np.argmin(np.sum(error**2, axis=1)))
        s = self.s[closest] + fraction[closest] * self.length[closest]
        self.progress = max(self.progress, s)
        return self.s[-1] - self.progress

    def command(self, pose, speed, lookahead, stop=True):
        x, y, yaw = pose
        remaining = self._project(x, y)
        if remaining <= 0.009 or (not stop and remaining < 0.045):
            return None

        # Extend the last tangent so lateral noise cannot induce a spin at a stop.
        target = self.progress + lookahead
        index = min(int(np.searchsorted(self.s, target)) - 1, len(self.delta) - 1)
        direction = self.delta[index] / self.length[index]
        tx, ty = self.xy[index] + direction * (target - self.s[index])
        dx, dy = tx - x, ty - y
        lateral = dy * cos(yaw) - dx * sin(yaw)
        curvature = 2 * lateral / max(0.0025, dx * dx + dy * dy)
        limit = min(abs(speed), 1.06 / max(0.01, abs(curvature)))
        if stop:
            # Gazebo allows at most 0.50 m/s². Reserve margin for command lag.
            limit = min(limit, sqrt(0.68 * max(0.0, remaining - 0.006)))
        velocity = limit if speed > 0 else -limit
        return float(velocity), float(velocity * curvature)
