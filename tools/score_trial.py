"""Conservative replay of the seven AutoRace 2026 stations from Gazebo telemetry."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from banner import wheel_clearance


class Trace:
    def __init__(self, folder):
        self.draw = json.loads((folder / 'layout.json').read_text())
        with (folder / 'trajectory.csv').open() as stream:
            self.rows = list(csv.DictReader(stream))
        self.prepare()

    def prepare(self):
        if len(self.rows) < 2:
            raise ValueError('Missing trajectory')
        for key in ('t', 'x', 'y', 'yaw', 'v', 'w', 'cmd_v', 'cmd_w'):
            values = np.array([float(row[key]) for row in self.rows])
            if not np.all(np.isfinite(values)):
                raise ValueError(f'Invalid telemetry: {key}')
            setattr(self, key, values)
        self.light = np.array([row['light'] for row in self.rows])
        self.open = np.array([row['gate'] == 'open' for row in self.rows])
        self.c, self.s = np.cos(self.yaw), np.sin(self.yaw)
        self.still = ((abs(self.v) < .009) & (abs(self.w) < .03) &
                      (abs(self.cmd_v) < .001) & (abs(self.cmd_w) < .001))

    def point(self, ahead, left):
        return np.column_stack((self.x + ahead * self.c - left * self.s,
                                self.y + ahead * self.s + left * self.c))

    def time(self, mask, after=-1.0):
        indices = np.flatnonzero(mask & (self.t > after))
        return float(self.t[indices[0]]) if indices.size else float('inf')

    def hold(self, mask, after=-1.0):
        """Longest contiguous rest, allowing 3 mm and 0.02 rad numerical drift."""
        active = mask & self.still & (self.t > after)
        edges = np.diff(np.r_[False, active, False].astype(int))
        best = (0.0, float('inf'))
        for i, end in zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)):
            span = slice(i, end)
            if np.ptp(self.x[span]) > .003 or np.ptp(self.y[span]) > .003:
                continue
            if np.ptp(np.unwrap(self.yaw[span])) > .02:
                continue
            elapsed = float(self.t[end - 1] - self.t[i])
            if elapsed > best[0]:
                best = elapsed, float(self.t[i])
        return best

    def box_gap(self, bx, by, half_x, half_y):
        """Separating-axis clearance using a conservative full-width chassis."""
        centre = self.point(-0.0735, 0)
        dx, dy = bx - centre[:, 0], by - centre[:, 1]
        a, b = .1395, .11025
        return np.maximum.reduce([
            abs(dx) - half_x - a * abs(self.c) - b * abs(self.s),
            abs(dy) - half_y - a * abs(self.s) - b * abs(self.c),
            abs(dx * self.c + dy * self.s) - a - half_x * abs(self.c) - half_y * abs(self.s),
            abs(dy * self.c - dx * self.s) - b - half_x * abs(self.s) - half_y * abs(self.c),
        ])


def rounded(value):
    return round(float(value), 4) if np.isfinite(value) else None


def score(a):
    t, x, y = a.t, a.x, a.y
    points = {}
    diagnostics = []
    green = a.time(a.light == 'green')
    start = a.time((x > -1.40) & (y < -1.4))
    waiting = t < green
    correct_start = (set(a.light[waiting]) == {'red', 'yellow'} and
                     np.all(abs(x[waiting] + 1.42) <= .005) and
                     np.all(abs(y[waiting] + 1.74) <= .005) and
                     np.all(abs(a.cmd_v[waiting]) < .001) and np.all(abs(a.cmd_w[waiting]) < .001))
    points['light'] = 5 if correct_start and green < start < np.inf else 0

    entry = a.time((x >= -1.26) & (y < -1.415) & (a.c > .9), green)
    brake_s, brake_time = a.hold((x >= 1.12) & (x <= 1.48) & (y < -1.415), entry)
    accel_s = brake_time - entry if np.isfinite(entry) else np.inf
    points['braking'] = 4 if brake_s >= 1 else 0
    points['sprint_bonus'] = 2 if brake_s >= 1 and accel_s <= 12.0 else 0

    wheels = np.stack([a.point(0, .0969), a.point(0, -.0969), a.point(-.168, 0)], axis=1)
    margin = wheel_clearance(wheels.reshape(-1, 2)).reshape(len(t), 3).min(axis=1)
    if margin.min() <= 0:
        diagnostics.append(f'Wheel outside verified road margin at t={t[margin.argmin()]:.2f}')
    cursor = entry
    for i, cy in enumerate((-.47, .21), 1):
        above = (abs(y - cy) < .045) & (a.s > .85) & (x > 1.75) & (t > cursor)
        across = a.time((y > cy + .22) & (x > 1.75), cursor)
        on_bump = above.any() and np.all(abs(wheels[above, :, 0] - 2.10) <= .31)
        points[f'bump_{i}'] = 2 if on_bump and np.isfinite(across) else 0
        cursor = across
    for cx, cy in ((1.46, 1.72), (.84, 1.355), (.22, 1.72)):
        cursor = a.time((abs(x - cx) < .075) & (abs(y - cy) < .20) & (a.c < -.65), cursor)
    points['zigzag'] = 4 if np.isfinite(cursor) and np.all(margin[(t >= entry) & (t <= cursor)] > 0) else 0

    gaps = []
    side = -1 if a.draw['first'] == 'left' else 1
    for i, bx in enumerate((-.19, -.68, -1.17), 1):
        by = 1.72 + side * .188
        gap = a.box_gap(bx, by, .0425, .09).min()
        gaps.append(rounded(gap))
        alongside = a.time((abs(x - bx) < .04) & (y > 1.36) & ((y - by) * side < 0), cursor)
        cursor = a.time((x < bx - .27) & (y > 1.34), alongside)
        points[f'block_{i}'] = 3 if gap > 0 and np.isfinite(cursor) else 0
        side *= -1

    free_x = -.68 if a.draw['occupied'] == 'left' else -1.22
    occupied_x = -1.90 - free_x
    if a.box_gap(occupied_x, .87, .06, .09).min() <= 0:
        diagnostics.append('Chassis intersects occupied parking marker')
    front = a.point(.066, 0)
    into_bay = a.time((abs(front[:, 0] - free_x) < .26) & (front[:, 1] >= .48) &
                      (front[:, 1] < .60) & (a.s > .8) & (a.v > .01), cursor)
    inside = np.ones(len(t), bool)
    for vx in (-.213, .066):
        for vy in (-.11025, .11025):
            p = a.point(vx, vy)
            inside &= (abs(p[:, 0] - free_x) < .2595) & (p[:, 1] >= .48) & (p[:, 1] < 1.1595)
    park_s, parked = a.hold(inside, into_bay)
    back = a.time((abs(y - .04) < .15) & (a.c > .85) & (a.v > .02), parked + 2.0)
    points['free_bay'] = 2 if np.isfinite(into_bay) else 0
    points['parking'] = 5 if park_s >= 2 else 0
    points['exit'] = 2 if park_s >= 2 and np.isfinite(back) else 0

    throat = (abs(y + .88) < .185) & (a.c < -.9)
    nose = front[:, 0] - .11025 * abs(a.s)
    gate_s, stopped = a.hold(throat & ~a.open & (nose >= -.621) & (nose <= -.24), back)
    opened = a.time(a.open, stopped)
    passage = a.time(throat & (x < -1.24) & a.open, opened)
    closed_crossing = np.any(throat & ~a.open & (nose < -.64))
    points['stop_line'] = 4 if gate_s >= 3.0 and not closed_crossing else 0
    points['barrier'] = 4 if np.isfinite(passage) and not closed_crossing else 0
    if closed_crossing:
        diagnostics.append('Passed stop line with gate down')

    hairpin = a.time((x < -1.95) & (y < -1.25), passage)
    finish = a.time((x > -1.42) & (y < -1.415) & (a.c > .85), hairpin)
    lap = finish - green if np.isfinite(green) else np.inf
    end_s, _ = a.hold((x > -1.42) & (y < -1.415), finish)
    points['finish'] = 3 if lap <= 240 else 0
    points['final_stop'] = 2 if end_s >= .5 and a.still[-1] and lap <= 240 else 0
    if np.max(np.diff(t)) > .25 or np.any(np.diff(t) <= 0):
        diagnostics.append('Discontinuous telemetry')
    if np.max(np.hypot(np.diff(x), np.diff(y))) > .11:
        diagnostics.append('Discontinuous model position')
    return dict(draw=a.draw, points=points, score=sum(points.values()), issues=diagnostics,
                verified=sum(points.values()) == 50 and not diagnostics,
                lap_s=rounded(lap), sprint_s=rounded(accel_s), brake_s=rounded(brake_s),
                parking_s=rounded(park_s), gate_s=rounded(gate_s), stop_s=rounded(end_s),
                wheel_margin_m=rounded(margin.min()), block_gaps_m=gaps, samples=len(t))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    args = parser.parse_args()
    result = score(Trace(args.folder))
    (args.folder / 'score.json').write_text(json.dumps(result, indent=2) + '\n')
    print('RESULT', json.dumps(result))
    if not result['verified']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
