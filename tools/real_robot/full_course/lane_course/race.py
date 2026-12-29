"""Event-driven AutoRace controller. Time and pose come from the ROS adapter."""
from dataclasses import dataclass
from math import copysign, pi, sqrt

from . import course
from .course import Path, angle_error


STOP = (0.0, 0.0)


@dataclass(frozen=True)
class Speeds:
    sprint: float = 0.37
    cruise: float = 0.28
    zigzag: float = 0.215
    slalom: float = 0.195
    parking: float = 0.18

    def __post_init__(self):
        if not all(0.0 < v <= 0.40 for v in vars(self).values()) or self.parking > 0.25:
            raise ValueError('Speed outside differential drive limits')


# The real robot cannot turn on the spot: drive into the bay on a curve and
# back out along the same curve, so both wheels always turn the same way.
BAY_RADIUS = 0.32


class Race:
    def __init__(self, speeds=Speeds()):
        self.speeds = speeds
        self.state = 'WAIT_GREEN'
        self.path = None
        self.still_since = None
        self.start_time = None
        self.bay = None
        self.first = None

    def _enter(self, state, points=None):
        self.state = state
        self.still_since = None
        self.path = Path(points) if points is not None else None

    def _held(self, now, stopped, duration):
        if not stopped:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = now
        return self.still_since is not None and now - self.still_since >= duration

    def interrupt(self):
        # A gap in measurements is not evidence that the car stood still.
        self.still_since = None

    def step(self, now, pose, velocity, scene):
        """Return (linear.x, angular.z) from fresh, synchronised observations."""
        if self.start_time is not None and now - self.start_time > 240 and self.state != 'DONE':
            self._enter('TIMEOUT')
        if self.state in ('DONE', 'TIMEOUT'):
            return STOP
        if self.state == 'WAIT_GREEN':
            if not scene.green:
                return STOP
            self.start_time = now
            self._enter('SPRINT', [course.START, course.BRAKE])

        stopped = abs(velocity[0]) < 0.009 and abs(velocity[1]) < 0.03
        if self.state == 'BRAKE_HOLD':
            if self._held(now, stopped, 1.18):
                self._enter('BUMPS_ZIGZAG', course.approach())
            return STOP
        if self.state == 'PARK_HOLD':
            if self._held(now, stopped, 2.22):
                self._enter('REVERSE', self.bay_curve[::-1])
            return STOP
        if self.state == 'WAIT_GATE':
            if self._held(now, stopped, 0.20) and scene.gate_open:
                self._enter('FINISH', course.home_straight())
            return STOP
        if self.state in ('TURN_IN', 'TURN_OUT'):
            return self._turn(pose, stopped)
        return self._follow(pose, scene)

    @property
    def entry(self):
        return course.BAY_X[self.bay] - BAY_RADIUS, course.PARK_ROAD_Y

    @property
    def bay_curve(self):
        x, y = self.entry
        return [*course.arc(x, y + BAY_RADIUS, BAY_RADIUS, -pi / 2, 0.0), self.parked]

    @property
    def parked(self):
        return course.BAY_X[self.bay], course.PARK_Y

    def _turn(self, pose, stopped):
        entering = self.state == 'TURN_IN'
        error = angle_error(pi / 2 if entering else 0.0, pose[2])
        # Start coasting within 4 degrees, accept only within 2 degrees at rest.
        if abs(error) <= (0.035 if stopped else 0.070):
            if stopped:
                if entering:
                    self._enter('PARK_IN', [self.entry, self.parked])
                else:
                    self._enter('TO_GATE', course.to_barrier(self.bay))
            return STOP
        speed = min(1.05, 2.3 * abs(error), sqrt(3.2 * abs(error)))
        return 0.0, copysign(speed, error)

    def _follow(self, pose, scene):
        x, y, _ = pose
        v = self.speeds
        lookahead = 0.195
        stop = True
        speed = v.cruise
        if self.state == 'SPRINT':
            speed = v.sprint
        elif self.state == 'BUMPS_ZIGZAG':
            if y > 1.12:
                speed, lookahead = v.zigzag, 0.155
            # Join the free-side line before finishing the last zigzag.
            if (0.30 < x <= 0.62 and y > 1.34 and scene.first in ('left', 'right')
                    and abs(angle_error(pose[2], pi)) < 1.0):
                self.first = scene.first
                route = course.roadworks(self.first)
                peak = next(i for i, (px, _) in enumerate(route)
                            if px <= course.BLOCK_X[0]-0.009)
                target = route[peak][1]
                # Ease into the offset, then hold it alongside the first box.
                span = x-0.09
                lead = [(x-span*t, y+(target-y)*t*t*(3-2*t))
                        for t in (i/24 for i in range(25))]
                self._enter('ROADWORKS', lead + route[peak:])
                return self._follow(pose, scene)
            stop = scene.first is None
        elif self.state == 'ROADWORKS':
            if y > 1.34 and x > -1.60:
                speed, lookahead = v.slalom, 0.145
            stop = scene.free is None
        elif self.state in ('APPROACH_BAY', 'PARK_IN', 'REVERSE'):
            speed = -v.parking if self.state == 'REVERSE' else v.parking
            stop = self.state != 'APPROACH_BAY'
            if self.state != 'APPROACH_BAY':
                lookahead = 0.16

        cmd = self.path.command(pose, speed, lookahead, stop)
        if cmd is not None:
            return cmd

        if self.state == 'SPRINT':
            self._enter('BRAKE_HOLD')
        elif self.state == 'BUMPS_ZIGZAG' and scene.first is not None:
            self.first = scene.first
            self._enter('ROADWORKS', course.roadworks(self.first))
            return self._follow(pose, scene)
        elif self.state == 'ROADWORKS' and scene.free is not None:
            self.bay = scene.free
            self._enter('APPROACH_BAY', [(-1.60, course.PARK_ROAD_Y), self.entry])
            return self._follow(pose, scene)
        elif self.state == 'APPROACH_BAY':
            self._enter('PARK_IN', self.bay_curve)
            return self._follow(pose, scene)
        elif self.state == 'PARK_IN':
            self._enter('PARK_HOLD')
        elif self.state == 'REVERSE':
            self._enter('TO_GATE', [self.entry, *course.to_barrier(self.bay)])
        elif self.state == 'TO_GATE':
            self._enter('WAIT_GATE')
        elif self.state == 'FINISH':
            self._enter('DONE')
        return STOP
