"""Wheel 0 is left. Positive yaw turns left in base_link."""
import math


class Balance:
    def __init__(self, track):
        if not math.isfinite(track) or track <= 0:
            raise ValueError('Measure wheel centre spacing in metres')
        self.track = track
        self.prev = self.rates = None
        self.reset()

    def reset(self):
        self.active = self.last_cmd = None
        self.trim = 0.0
        self.stuck_since = None

    def sample(self, stamp, left, right, now):
        old = self.prev
        self.rates = None
        if not all(map(math.isfinite, (stamp, left, right))) or stamp <= 0:
            self.prev = None
            self.reset()
            return
        self.prev = stamp, left, right, now
        if old is None:
            return
        dt = stamp - old[0]
        if not .01 <= dt <= .75 or abs(now-old[3]-dt) > .25:
            self.reset()
            return
        l, r = (left-old[1])/dt, (right-old[2])/dt
        if max(abs(l), abs(r)) > 2:
            self.reset()
            return
        self.rates = l, r
        if self.active is None or now-self.last_cmd > .3 or old[3] < self.active:
            self.trim = 0.
            return
        if min(l, r) < .003:
            self.trim = 0.
            if self.stuck_since is None:
                self.stuck_since = old[3]
            return
        self.stuck_since = None
        # Fractional speed difference, bounded and filtered per sensor update.
        error = (l-r)/max(l, r)
        target = 0 if abs(error) < .05 else max(-.15, min(.15, .4*error))
        self.trim = .5*self.trim + .5*target

    def command(self, v, w, now):
        if (self.rates is None or now-self.prev[3] > .75 or
                not math.isfinite(v) or not math.isfinite(w)):
            self.reset()
            return 0., 0.
        if v <= 0 or w != 0:
            self.reset()
            return v, w
        if self.last_cmd is None or now-self.last_cmd > .3:
            self.reset()
            self.active = now
        self.last_cmd = now
        if (self.stuck_since is not None and now-self.stuck_since >= .5) or min(self.rates) < -.01:
            return 0., 0.
        # Apply the runtime cap before trimming. Never raise either wheel target.
        v = min(v, .1)
        yaw = max(-.08, min(.08, -v*self.trim/self.track))
        return v-abs(yaw)*self.track/2, yaw
