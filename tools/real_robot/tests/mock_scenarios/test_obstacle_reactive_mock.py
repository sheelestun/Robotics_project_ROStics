#!/usr/bin/env python3
import math
import sys
import time
from types import SimpleNamespace

import cv2
import numpy as np

sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[2]))
import obstacle_core as oc


class SimWorld:
    """Static axis-aligned boxes in start frame; exact raycast visibility with occlusion."""

    def __init__(self, blocks, wall_y=0.55, x_end=4.3):
        # blocks: list of (s_center, y_center, hx, hy)
        self.block_boxes = [(bx - hx, bx + hx, by - hy, by + hy) for (bx, by, hx, hy) in blocks]
        self.all_boxes = [
            (-0.4, x_end, wall_y, wall_y + 0.05),
            (-0.4, x_end, -wall_y - 0.05, -wall_y),
            (x_end, x_end + 0.05, -wall_y - 0.05, wall_y + 0.05),
        ] + self.block_boxes
        # dense points on all box perimeters for conservative live clearance estimate
        pts = []
        for (x0, x1, y0, y1) in self.all_boxes:
            for x in np.arange(x0, x1 + 1e-9, 0.01):
                pts.append((x, y0))
                pts.append((x, y1))
            for y in np.arange(y0, y1 + 1e-9, 0.01):
                pts.append((x0, y))
                pts.append((x1, y))
        self.perim_pts = np.array(pts, dtype=float)

    def raycast_base(self, rx, ry, psi, n_rays=180):
        """Return visible hit points in robot base frame (x_b forward, y_b left)."""
        c, s = math.cos(psi), math.sin(psi)
        # lidar origin in start frame: base offset (-0.13, 0) rotated by psi
        lx = rx + (-0.13) * c
        ly = ry + (-0.13) * s
        # robot body directions in start frame: fwd=(c,s), left=(-s,c)
        out = []
        for i in range(n_rays):
            az_body = -math.radians(100) + i * (math.radians(200.0) / (n_rays - 1))  # body azimuth CCW from nose (-100..+100 deg)
            # direction in start frame: cos(az)*fwd + sin(az)*left
            dir_x = math.cos(az_body) * c + math.sin(az_body) * (-s)
            dir_y = math.cos(az_body) * s + math.sin(az_body) * c
            best_t = 8.0
            for (x0, x1, y0, y1) in self.all_boxes:
                tmin, tmax = -1e9, 1e9
                if abs(dir_x) < 1e-9:
                    if lx < x0 or lx > x1:
                        continue
                else:
                    ta, tb = (x0 - lx) / dir_x, (x1 - lx) / dir_x
                    if ta > tb:
                        ta, tb = tb, ta
                    tmin, tmax = max(tmin, ta), min(tmax, tb)
                if abs(dir_y) < 1e-9:
                    if ly < y0 or ly > y1:
                        continue
                else:
                    ta, tb = (y0 - ly) / dir_y, (y1 - ly) / dir_y
                    if ta > tb:
                        ta, tb = tb, ta
                    tmin, tmax = max(tmin, ta), min(tmax, tb)
                if tmax >= tmin and tmin > 0.0 and tmin < best_t:
                    best_t = tmin
            # convert hit point to robot base frame relative to axle (rx,ry): hit world = l_origin + best_t*dir
            hx_w = lx + best_t * dir_x
            hy_w = ly + best_t * dir_y
            dxw = hx_w - rx
            dyw = hy_w - ry
            xb = dxw * c + dyw * s
            yb = -dxw * s + dyw * c
            # lidar range check r_lidar >= 0.12
            r_lid = math.hypot(xb + 0.13, yb)
            if 0.12 <= r_lid <= 8.0 and best_t < 8.0:
                out.append((xb, yb))
        return np.array(out, dtype=float) if out else np.zeros((0, 2))

    def true_body_clearance(self, rx, ry, psi):
        ca, sa = math.cos(psi), math.sin(psi)
        # dense interior+boundary grid of OBB in world coords (exact to ~2mm, vectorized per box)
        ts = np.linspace(-oc.BODY_A, oc.BODY_A, 17)
        us = np.linspace(-oc.BODY_B, oc.BODY_B, 13)
        T, U = np.meshgrid(ts, us, indexing='ij')
        ox = rx + oc.BODY_CX * ca
        oy = ry + oc.BODY_CX * sa
        Px = (ox + T * ca - U * sa).ravel()
        Py = (oy + T * sa + U * ca).ravel()
        overall = 1e9
        for (x0, x1, y0, y1) in self.all_boxes:
            dx = np.maximum(np.maximum(x0 - Px, 0.0), Px - x1)
            dy = np.maximum(np.maximum(y0 - Py, 0.0), Py - y1)
            d = np.hypot(dx, dy)
            inside = (dx == 0.0) & (dy == 0.0)
            if np.any(inside):
                pen = np.minimum(np.minimum(Px - x0, x1 - Px), np.minimum(Py - y0, y1 - Py))
                d[inside] = -pen[inside]
            m = float(np.min(d))
            if m < overall:
                overall = m
        return overall


class FakeNode:
    def __init__(self, world):
        self.world = world
        self.sim_t = 6000.0
        self.status = SimpleNamespace(armed=False, mode=4, failsafe=[])
        self.status_rx = self.sim_t
        self.px = 0.0
        self.py = 0.0
        self.pose_rx = self.sim_t
        self.w_meas = 0.0
        self.w_stamp = self.sim_t
        self.v_real = 0.0
        self.accel_norm = 9.81
        self.gyro_xy = 0.0
        self.scan_rx = self.sim_t
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.v_phys = 0.0
        self.w_phys = 0.0
        self.v_cmd_in = 0.0
        self.w_cmd_in = 0.0
        self.s_des_int = 0.0
        self.int_i = 0.0
        self.armed_calls = 0
        self.sensor_accum = 0.0
        self.scan_accum = 0.0
        self._scan_cache = np.zeros((0, 2))
        self._true_min_clear = 10.0

    def now(self):
        return self.sim_t

    def drain(self):
        pass

    def spin_for(self, sec):
        end = self.sim_t + sec
        h = 0.01
        while self.sim_t < end - 1e-9:
            dt = min(h, end - self.sim_t)
            self._integrate(dt)
            self.sim_t += dt

    def _integrate(self, dt):
        if self.status.armed and self.status.mode == 15:
            w_target = self.w_cmd_in if abs(self.w_cmd_in) >= 0.04 else 0.0
            self.w_phys += (w_target - self.w_phys) * min(1.0, dt / 0.28)
            target_speed = self.v_cmd_in
            rate = (2.5 if abs(target_speed) < abs(self.s_des_int) else 2.0)
            step = min(abs(target_speed - self.s_des_int), rate * dt)
            self.s_des_int += math.copysign(step, target_speed - self.s_des_int)
            if abs(target_speed) < 1e-6:
                if abs(self.s_des_int) <= 0.0 and abs(self.v_phys) <= 0.10:
                    thr = 0.0
                    self.int_i = 0.0
                else:
                    err = self.s_des_int - self.v_phys
                    self.int_i = max(-0.5, min(0.5, self.int_i + 0.2 * err * dt))
                    thr = 0.625 * self.s_des_int + 0.2 * err + self.int_i
            else:
                err = self.s_des_int - self.v_phys
                self.int_i = max(-0.5, min(0.5, self.int_i + 0.2 * err * dt))
                thr = 0.625 * self.s_des_int + 0.2 * err + self.int_i
            thr = max(-0.90, min(0.90, thr))
        else:
            thr = 0.0
            self.s_des_int = 0.0
            self.int_i = 0.0
            self.w_phys *= max(0.0, 1.0 - dt * 6.0)

        mu_s, mu_k = 0.30 * 2.3 * 0.9, 0.26 * 2.3 * 0.9
        c_drag = 0.9
        a_motor = 2.3 * thr
        v = self.v_phys
        if abs(v) < 1e-6:
            if abs(a_motor) <= mu_s:
                v_next = 0.0
            else:
                v_next = (a_motor - math.copysign(mu_k, a_motor)) * dt
                if v_next * a_motor < 0:
                    v_next = 0.0
        else:
            a_res = mu_k + c_drag * abs(v)
            v_next = v + (a_motor - math.copysign(a_res, v)) * dt
            if v_next * v < 0:
                v_next = 0.0 if abs(a_motor) <= mu_s else a_motor * dt * 0.2
        self.v_phys = max(-0.1, min(1.0, v_next))
        self.theta += self.w_phys * dt
        self.x += self.v_phys * math.cos(self.theta) * dt
        self.y += self.v_phys * math.sin(self.theta) * dt

        # track true collision clearance at high rate while moving
        if abs(self.v_phys) > 0.005 or abs(self.w_phys) > 0.02:
            tc = self.world.true_body_clearance(self.x, self.y, self.theta)
            if tc < self._true_min_clear:
                self._true_min_clear = tc

        self.scan_accum += dt
        if self.scan_accum >= 0.12:  # refresh raycast scan every 0.12s simulated (10 Hz lidar)
            self.scan_accum = 0.0
            self._scan_cache = self.world.raycast_base(self.x, self.y, self.theta)
            self.scan_rx = self.sim_t

        self.sensor_accum += dt
        while self.sensor_accum >= 0.05 - 1e-9:
            self.sensor_accum -= 0.05
            self.px = self.x + 0.0004 * math.sin(self.sim_t * 7.0)
            self.py = self.y + 0.0004 * math.cos(self.sim_t * 5.0)
            self.pose_rx = self.sim_t
            self.v_real = max(0.0, abs(self.v_phys) + (0.001 * math.sin(self.sim_t * 11.0) if abs(self.v_phys) > 0.01 else 0.0))
            self.w_meas = self.w_phys + 0.001 * math.sin(self.sim_t * 13.0)
            self.w_stamp = self.sim_t
            self.status_rx = self.sim_t

    def prearm(self):
        return 'true'

    def get_params(self, names):
        return {'ARMING_SKIPCHK': 0.0}

    def set_mode(self, m):
        self.status.mode = m
        return True

    def set_arm(self, val):
        self.status.armed = bool(val)
        if val:
            self.armed_calls += 1
        return True

    def send_twist(self, v, w):
        self.v_cmd_in = float(v)
        self.w_cmd_in = float(w)

    def hard_stop(self):
        self.status.mode = 4
        self.status.armed = False
        self.v_cmd_in = 0.0
        self.w_cmd_in = 0.0

    def verify_hold_disarm(self, attempts=3, timeout_each=2.5):
        self.hard_stop()
        self.spin_for(0.05)
        return self.status.mode == 4 and not self.status.armed

    def get_scan_points_base(self):
        return self._scan_cache

    def get_front_corridor_min_x(self, half_w, x_max):
        pts = self._scan_cache
        if pts is None or len(pts) == 0:
            return None
        sel = (np.abs(pts[:, 1]) < half_w) & (pts[:, 0] > 0.0) & (pts[:, 0] < x_max)
        return float(np.min(pts[sel, 0])) if np.any(sel) else None


def save_map(path, world, samples, first_plan, title):
    canvas = np.full((820, 900, 3), 255, dtype=np.uint8)
    scale = 165.0
    ox, oy = 450.0, 740.0

    def px(s, y):
        return int(round(ox - y * scale)), int(round(oy - s * scale))

    for (x0, x1, y0, y1) in world.all_boxes:
        c1 = px(x1, y1)  # (S=x, Y=y)
        c2 = px(x0, y0)
        cv2.rectangle(canvas, c1, c2, (40, 40, 40), -1)

    if first_plan.get('s_grid') is not None:
        for i in range(len(first_plan['s_grid']) - 1):
            cv2.line(canvas, px(first_plan['s_grid'][i], first_plan['y_arr'][i]), px(first_plan['s_grid'][i + 1], first_plan['y_arr'][i + 1]), (180, 220, 180), 1)

    if samples:
        for i in range(len(samples) - 1):
            cv2.line(canvas, px(samples[i]['s'], samples[i]['y']), px(samples[i + 1]['s'], samples[i + 1]['y']), (220, 50, 20), 2)

    for gm in range(0, 5):
        p1, p2 = px(gm, -1.2), px(gm, 1.2)
        cv2.line(canvas, p1, p2, (230, 230, 230), 1)
    cv2.putText(canvas, title[:115], (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (10, 10, 10), 1)
    cv2.imwrite(path, canvas)


def run_case(name, blocks, wall_y, goal_s, expect_plan=True, extra_cfg=None):
    world = SimWorld(blocks, wall_y=wall_y, x_end=goal_s + 0.9)
    cfg = oc.ObstacleConfig(mission_goal_s=goal_s)
    if extra_cfg:
        for k, v in extra_cfg.items():
            setattr(cfg, k, v)
    # initial scan at rest
    pts0 = world.raycast_base(0.0, 0.0, 0.0)
    first_plan = oc.make_avoid_plan(0.0, 0.0, 0.0, pts0, cfg, require_initial_ok=True)
    print(f'=== {name} ===')
    print('initial plan_ok:', first_plan['plan_ok'], 'visible obs at start:', first_plan['n_obs_visible'],
          'expected min gap:', first_plan['expected_min_gap_m'], 'sides:', first_plan['sides_all'])
    assert first_plan['plan_ok'] == expect_plan
    if not expect_plan:
        node = FakeNode(world)
        rep, _ = oc.run_avoid_mission(node, cfg, first_plan, log_fn=lambda s: None)
        assert node.armed_calls == 0 and rep['hold_disarm_verified'] is True
        print('NOT ARMED on unsafe initial plan — OK')
        return

    node = FakeNode(world)
    t_start = time.monotonic()
    rep, samples = oc.run_avoid_mission(node, cfg, first_plan, log_fn=lambda s: None)
    dt_real = time.monotonic() - t_start
    print(f"stop={rep['stop_reason']} s_end={rep['final_s_m']} y_end={rep['final_y_m']} true=({node.x:.3f},{node.y:.3f}) "
          f"live_min_clr={rep['min_live_body_clearance_m']} TRUE_min_box_clr={node._true_min_clear:.4f} hold_disarm={rep['hold_disarm_verified']} sim_run_wall_ms={int(dt_real*1000)}")
    save_map(f'/tmp/reactive_{name}.png', world, samples, first_plan, f'{name}: stop={rep["stop_reason"]} s={rep["final_s_m"]} true_min_clr={node._true_min_clear:.3f}m')
    assert rep['hold_disarm_verified'] is True and rep['skip_end'] == 0.0
    assert node._true_min_clear > 0.02, f'COLLISION! true clearance {node._true_min_clear}'
    assert rep['stop_reason'] == 'avoidance_complete', (rep['stop_reason'], rep['notes'], rep.get('replans', [])[-5:])
    assert node._true_min_clear > 0.035, f'clearance too small {node._true_min_clear}'
    assert abs(node.y) < 0.16, f'did not return near center line: y={node.y}'


# 1. Regulation slalom 3 blocks left-right-left (8.5x18 cm); 3rd block OCCLUDED behind 1st on start!
run_case('reactive_slalom3_w55', [(0.85, 0.13, 0.0425, 0.09), (1.80, -0.13, 0.0425, 0.09), (2.75, 0.13, 0.0425, 0.09)], 0.55, 3.5)

# 2. Narrower room, 3 blocks shifted toward one side (must use free sides adaptively)
run_case('reactive_slalom3_shifted_w50', [(0.8, 0.18, 0.0425, 0.085), (1.7, -0.05, 0.0425, 0.085), (2.6, 0.16, 0.0425, 0.085)], 0.50, 3.4)

# 3. Impossible narrow pass -> initial plan rejected, robot never armed
run_case('reactive_impossible', [(1.0, 0.0, 0.10, 0.30)], 0.42, 3.0, expect_plan=False)

print('ALL_REACTIVE_AVOIDANCE_MOCK_PASSED')
