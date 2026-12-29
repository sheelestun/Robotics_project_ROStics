"""Camera and laser observations for the Lyrical simulator's robocar."""
from dataclasses import dataclass
from math import cos, sin

import numpy as np

from .course import BAY_X, BLOCK_X, BLOCK_Y, START, angle_error


def green_light(rgb):
    """Test the projected LED cluster at the fixed 2026 start pose."""
    h, w = rgb.shape[:2]
    # The green lens is at (200, 191), with red/yellow directly above it.
    # Restrict the veto to those lenses: the road also contains yellow tape.
    region = rgb[round(h * 177 / 480):round(h * 196 / 480),
                 round(w * 194 / 640):round(w * 208 / 640)]
    red, green, blue = region.transpose(2, 0, 1).astype(np.int16)
    split = round(h * 11 / 480)
    lit = (green > 180) & (green - red > 48) & (green - blue > 15)
    stop = (red > 195) & (red - blue > 65) & (red >= green - 12)
    return np.count_nonzero(lit[split:]) >= 2 and np.count_nonzero(stop[:split]) < 2


def laser_points(ranges, start, step, near, far):
    """Transform laser_frame into the leading-axle frame (yaw pi, x=-0.13)."""
    values = np.asarray(ranges, dtype=float)
    valid = np.isfinite(values) & (values >= near) & (values < far)
    angles = start + step * np.flatnonzero(valid)
    return np.column_stack((-0.13 - values[valid] * np.cos(angles),
                            -values[valid] * np.sin(angles)))


def world_points(local, pose):
    x, y, yaw = pose
    c, s = cos(yaw), sin(yaw)
    return local @ np.array([[c, s], [-s, c]]) + [x, y]


class Position:
    """Integrate wheel travel along IMU headings from the known starting line."""

    def __init__(self):
        self.x, self.y = START
        self.yaw = 0.0
        self.previous = None

    def pose(self):
        return self.x, self.y, self.yaw

    def odometry(self, ox, oy, odom_yaw):
        if self.previous is not None:
            px, py, prev_yaw, heading = self.previous
            orientation = prev_yaw + angle_error(odom_yaw, prev_yaw) / 2
            distance = (ox - px) * cos(orientation) + (oy - py) * sin(orientation)
            direction = heading + angle_error(self.yaw, heading) / 2
            self.x += distance * cos(direction)
            self.y += distance * sin(direction)
        self.previous = ox, oy, odom_yaw, self.yaw


@dataclass
class Observations:
    green: bool = False
    first: str | None = None
    free: str | None = None
    gate_open: bool = False
    front_blocked: bool = False
    rear_blocked: bool = False


class Votes:
    """Require the same positive detection in consecutive scans."""

    def __init__(self):
        self.choice = None
        self.count = 0

    def vote(self, choice):
        self.count = self.count + 1 if choice == self.choice else 1
        self.choice = choice
        return choice if self.count >= 3 else None


class Perception:
    def __init__(self):
        self.scene = Observations()
        self.blocks = Votes()
        self.parking = Votes()
        self.signal = Votes()
        self.raised = Votes()
        self.saw_flag = False

    def camera(self, rgb):
        self.scene.green = bool(self.signal.vote(green_light(rgb)))

    def scan(self, points, pose):
        u, v = points.T
        distance = np.hypot(u + 0.13, v)
        self.scene.front_blocked = bool(np.any((distance < 0.35) & (u > 0) & (abs(v) < 0.095)))
        self.scene.rear_blocked = bool(np.any((distance < 0.30) & (u < -0.13) & (abs(v) < 0.11)))
        x, y, _ = pose
        wx, wy = world_points(points, pose).T
        if self.scene.first is None and 0.1 < x < 1.75 and y > 1.0:
            near = abs(wx - BLOCK_X[0]) < 0.12
            sides = [side for side, cy in BLOCK_Y.items()
                     if np.count_nonzero(near & (abs(wy - cy) < 0.145)) >= 3]
            # Real boxes can present a face closer than the banner centre.
            # Only accept a compact cluster on one side of the centreline.
            if 0.30 < x < 0.86 and y > 1.28 and cos(pose[2]) < -0.5:
                region = (wx > -0.32) & (wx < 0.08) & (u > 0.18) & (abs(wy-1.72) < 0.34)
                if region.any():
                    face = region & (wx >= wx[region].max()-0.12)
                    offsets = wy[face]-1.72
                    sides = []
                    if (np.ptp(wy[region]) <= 0.29 and len(offsets) >= 4 and 0.04 <= np.ptp(offsets) <= 0.29
                            and abs(np.median(offsets)) >= 0.07):
                        if offsets.min() > -0.02:
                            sides = ['right']
                        elif offsets.max() < 0.02:
                            sides = ['left']
            self.scene.first = self.blocks.vote(sides[0] if len(sides) == 1 else None)

        if self.scene.free is None and x < -1.30 and -0.25 < y < 1.15:
            roi = (wx > -1.68) & (wx < -0.25) & (wy > 0.50) & (wy < 1.15) & (u > -0.32)
            pts = np.column_stack((wx[roi], wy[roi]))
            occ = set()
            if len(pts) >= 5:
                d2 = np.sum((pts[:, None, :] - pts[None, :, :]) ** 2, axis=2)
                adj = (d2 < 0.075 ** 2) | np.eye(len(pts), dtype=bool)
                labels = np.arange(len(pts))
                for _ in range(12):
                    new_l = np.where(adj, labels[None, :], 10 ** 9).min(axis=1)
                    if np.array_equal(new_l, labels):
                        break
                    labels = new_l
                for lb in np.unique(labels):
                    c = pts[labels == lb]
                    if len(c) < 5 or np.ptp(c[:, 0]) > 0.45 or np.ptp(c[:, 1]) > 0.42:
                        continue
                    cxm = 0.5 * float(np.percentile(c[:, 0], 10) + np.percentile(c[:, 0], 90))
                    cym = 0.5 * float(np.percentile(c[:, 1], 10) + np.percentile(c[:, 1], 90))
                    if not (0.52 <= cym <= 1.14):
                        continue
                    side = min(BAY_X, key=lambda s: abs(cxm - BAY_X[s]))
                    if abs(cxm - BAY_X[side]) <= 0.30:
                        occ.add(side)
            choice = next(iter(occ)) if len(occ) == 1 else None
            taken = self.parking.vote(choice)
            if taken is not None:
                self.scene.free = 'right' if taken == 'left' else 'left'

        if -0.83 < x < 0.07 and abs(y + 0.88) < 0.17:
            near = abs(wx + 1.02) < 0.08
            flag = np.count_nonzero(near & (abs(wy + 0.983) < 0.085)) >= 2
            upright = np.any(near & (abs(wy + 0.65) < 0.07))
            self.saw_flag |= flag
            # Loss of the flag alone can be caused by an empty or dropped scan.
            self.scene.gate_open = bool(self.raised.vote(self.saw_flag and not flag and upright))
