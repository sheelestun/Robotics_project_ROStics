#!/usr/bin/env python3
import math
import sys
from types import SimpleNamespace

sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[2]))
from sprint_brake_core import SprintConfig, run_mission


class FakeNode:
    def __init__(self, th_stick=0.30, th_kin=0.26, k_acc=2.3, c_drag=0.95, yaw_drift=-0.04,
                 prearm_ok=True, lidar_clear0=4.5, accel_max=2.0, decel_max=2.5,
                 fail_green_switch=False, green_never_detected=False, roi_visible=True,
                 force_creep_in_yellow=False):
        self.sim_t = 2000.0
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
        self.front_clear_x = lidar_clear0
        self.scan_rx = self.sim_t

        self.prearm_ok = prearm_ok
        self.th_stick = th_stick
        self.th_kin = th_kin
        self.k_acc = k_acc
        self.c_drag = c_drag
        self.yaw_drift = yaw_drift
        self.lidar_clear0 = lidar_clear0
        self.accel_max = accel_max
        self.decel_max = decel_max
        self.fail_green_switch = fail_green_switch
        self.green_never_detected = green_never_detected
        self.roi_visible = roi_visible
        self.force_creep_in_yellow = force_creep_in_yellow

        self.screen_color = 'off'
        self._cam_prev_raw = None
        self._cam_votes = 0
        self._cam_stable = 'unknown'
        self._cam_obs = {'color': 'unknown', 'ts': self.sim_t}
        self.cam_accum = 0.0

        self.x = 0.0
        self.y = 0.0
        self.theta_ccw = 0.0
        self.v_phys = 0.0
        self.w_phys = 0.0
        self.v_cmd_in = 0.0
        self.w_cmd_in = 0.0
        self.s_des_int = 0.0
        self.int_i = 0.0
        self.armed_calls = 0
        self.sensor_accum = 0.0
        self.max_armed_cmd_w_when_waiting = 0.0
        self.nonzero_cmd_during_light_hold = 0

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
        # camera pipeline at ~15 fps with 3-vote hysteresis
        self.cam_accum += dt
        while self.cam_accum >= (1.0 / 15.0) - 1e-9:
            self.cam_accum -= (1.0 / 15.0)
            raw = self.screen_color if self.screen_color != 'off' else 'off'
            if raw == 'green' and self.green_never_detected:
                raw = 'yellow'
            if raw == self._cam_prev_raw:
                self._cam_votes += 1
            else:
                self._cam_prev_raw = raw
                self._cam_votes = 1
            if self._cam_votes >= 3 or self._cam_stable == 'unknown':
                if self._cam_votes >= 3:
                    self._cam_stable = raw
            self._cam_obs = {'color': self._cam_stable, 'raw_color': raw, 'ts': self.sim_t, 'fr': 0.3, 'fy': 0.0, 'fg': 0.0}

        # track commanded v,w for mission hold checks
        if self.status.armed and self.status.mode == 15 and getattr(self, '_in_light_hold', False):
            if abs(self.v_cmd_in) >= 0.001 or abs(self.w_cmd_in) >= 0.001:
                self.nonzero_cmd_during_light_hold += 1

        if self.status.armed and self.status.mode == 15:
            self.w_phys += (self.w_cmd_in - self.w_phys) * min(1.0, dt / 0.25)
            target_speed = self.v_cmd_in
            rate = (self.decel_max if self.decel_max > 0 else self.accel_max) if abs(target_speed) < abs(self.s_des_int) else self.accel_max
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
            self.w_phys *= max(0.0, 1.0 - dt * 5.0)

        mu_s = self.th_stick * self.k_acc * 0.9
        mu_k = self.th_kin * self.k_acc * 0.9
        a_motor = self.k_acc * thr
        v = self.v_phys
        if abs(v) < 1e-6:
            if abs(a_motor) <= mu_s:
                v_next = 0.0
            else:
                v_next = (a_motor - math.copysign(mu_k, a_motor)) * dt
                if v_next * a_motor < 0:
                    v_next = 0.0
        else:
            a_res = mu_k + self.c_drag * abs(v)
            a_net = a_motor - math.copysign(a_res, v)
            v_next = v + a_net * dt
            if v_next * v < 0.0:
                v_next = 0.0 if abs(a_motor) <= mu_s else a_motor * dt * 0.2
        self.v_phys = max(-0.2, min(2.0, v_next))

        # fault injection: robot physically creeps on yellow despite zero command
        if self.force_creep_in_yellow and self.status.armed and self.screen_color == 'yellow':
            self.v_phys = max(self.v_phys, 0.08)

        self.theta_ccw += self.w_phys * dt
        self.x += self.v_phys * math.cos(self.theta_ccw) * dt
        self.y += self.v_phys * math.sin(self.theta_ccw) * dt
        drift = self.yaw_drift * min(1.0, abs(self.v_phys) / 0.08) if (self.status.armed and self.status.mode == 15) else 0.0
        self.theta_ccw += drift * dt

        self.sensor_accum += dt
        while self.sensor_accum >= 0.05 - 1e-9:
            self.sensor_accum -= 0.05
            self.px = self.x + 0.0003 * math.sin(self.sim_t * 7.3)
            self.py = self.y + 0.0003 * math.cos(self.sim_t * 5.1)
            self.pose_rx = self.sim_t
            self.v_real = max(0.0, abs(self.v_phys) + (0.001 * math.sin(self.sim_t * 11.0) if abs(self.v_phys) > 0.005 else 0.0))
            self.w_meas = self.w_phys + drift + 0.001 * math.sin(self.sim_t * 13.0)
            self.w_stamp = self.sim_t
            self.status_rx = self.sim_t
            self.front_clear_x = max(0.0, self.lidar_clear0 - self.x)
            self.scan_rx = self.sim_t

    def prearm(self):
        return 'true' if self.prearm_ok else 'false'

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
        self._in_light_hold = False

    def verify_hold_disarm(self, attempts=3, timeout_each=2.5):
        self.hard_stop()
        self.spin_for(0.05)
        return self.status.mode == 4 and not self.status.armed

    def set_light_color(self, c):
        if c == 'green' and self.fail_green_switch:
            self.screen_color = 'yellow'
            return True
        self.screen_color = c
        return True

    def calibrate_light_roi(self, timeout_s=10.0):
        end = self.now() + min(timeout_s, 2.0)
        while self.now() < end:
            if self.screen_color == 'red' and self.roi_visible:
                self._cam_stable = 'red'
                self._cam_prev_raw = 'red'
                self._cam_votes = 3
                self._cam_obs = {'color': 'red', 'ts': self.now(), 'fr': 0.37}
                return {'roi': [100, 100, 300, 300]}
            self.spin_for(0.05)
        return None

    def get_light_observation(self):
        return dict(self._cam_obs)


# mark light-hold tracking by wrapping send_twist: simpler track in loop via node method flag set from outside? Instead inspect state via monitor
# override verify helpers cleanly: track states via a light wrap on run_mission's node.send_twist not needed — check nonzero cmd via samples in report

def run_case(name, node, cfg):
    logs = []
    # track light-hold command discipline via wrapper on send_twist:
    orig_send = node.send_twist
    state_box = {'light_hold': False}
    orig_mark_state = None
    def send_wrap(v, w):
        if state_box['light_hold'] and (abs(v) >= 0.001 or abs(w) >= 0.001):
            node.nonzero_cmd_during_light_hold += 1
        return orig_send(v, w)
    node.send_twist = send_wrap
    orig_set_mode = node.set_mode
    # detect light states via state_log after mission for command discipline from samples instead
    rep, samples = run_mission(node, cfg, log_fn=lambda s: logs.append(s))
    lh_samples = [s for s in samples if s['state'] in ('RED_HOLD', 'YELLOW_HOLD', 'GREEN_WAIT')]
    nonzero_lh = sum(1 for s in lh_samples if abs(s['cmd_v']) >= 0.001 or abs(s['cmd_w']) >= 0.001)
    s1 = rep.get('station1')
    m = rep.get('metrics') or {}
    print(f"=== {name} ===")
    print('stop_reason:', rep.get('stop_reason'), 'hold_disarm:', rep.get('hold_disarm_verified'), 'skip_end:', rep.get('skip_end'),
          'armed_calls:', node.armed_calls, 'final_screen:', node.screen_color, 'nonzero_cmd_in_light_hold:', nonzero_lh)
    if s1:
        print('STATION1:', s1)
    print('final_d:', rep.get('final_d_m'), 's2 pts:', m.get('points_station2_total'), 's2 brake_s:', m.get('brake_s'), 's2 accel_s:', m.get('accel_s_from_first_stvor_to_full_stop'))
    assert rep.get('hold_disarm_verified') is True
    assert rep.get('skip_end') == 0.0
    assert node.status.mode == 4 and not node.status.armed
    assert node.screen_color == 'off', 'light should be turned off at end'
    assert nonzero_lh == 0, 'must send exact (0,0) during every light-hold state'
    return rep, samples


cfg_common = dict(mode='outer_pi', sprint_speed=0.50, light_test=True, red_hold_s=3.0, yellow_hold_s=2.0, green_wait_timeout_s=6.0)

# 1. Normal station 1 + station 2
n1 = FakeNode()
rep1, s1 = run_case('normal_red_yellow_green_sprint', n1, SprintConfig(**cfg_common))
st1 = rep1['station1']
assert st1['points_light_physical'] == 5, st1
assert st1['points_light_score_trial'] == 5, st1
assert st1['reaction_from_green_cmd_to_move_s'] > 0.1, st1
assert st1['t_green_first_cam_obs_s'] > st1['t_green_cmd_s'], st1
assert st1['t_robot_moves_2cm_s'] > st1['t_green_first_cam_obs_s'], st1
assert rep1['metrics']['points_braking'] == 4, rep1['metrics']

# 2. Physical creep on yellow -> must abort before green and never arm-drive further
n2 = FakeNode(force_creep_in_yellow=True)
rep2, s2 = run_case('fault_creep_on_yellow_aborts', n2, SprintConfig(**cfg_common))
assert rep2['stop_reason'].startswith('false_start_motion'), rep2['stop_reason']
assert rep2['station1']['points_light_physical'] == 0
# robot should not have reached first stvor sprint
assert rep2['metrics']['t_from_start_to_first_stvor_s'] is None

# 3. Screen fails to switch to green -> robot waits in GREEN_WAIT on (0,0), never moves, stops after timeout
n3 = FakeNode(fail_green_switch=True)
rep3, s3 = run_case('fault_green_switch_fails_no_motion', n3, SprintConfig(**cfg_common))
assert rep3['stop_reason'] == 'green_not_detected_timeout', rep3['stop_reason']
assert rep3['station1']['t_robot_moves_2cm_s'] is None
assert rep3['station1']['points_light_physical'] == 0

# 4. Green displayed but camera never confirms -> no motion
n4 = FakeNode(green_never_detected=True)
rep4, s4 = run_case('fault_green_never_detected_no_motion', n4, SprintConfig(**cfg_common))
assert rep4['stop_reason'] == 'green_not_detected_timeout', rep4['stop_reason']
assert rep4['station1']['t_robot_moves_2cm_s'] is None

# 5. Screen not visible at calibration -> never arms
n5 = FakeNode(roi_visible=False)
rep5, s5 = run_case('fault_light_not_visible_no_arm', n5, SprintConfig(**cfg_common))
assert n5.armed_calls == 0
assert rep5['hold_disarm_verified'] is True

print('ALL_LIGHT_SPRINT_MOCK_PASSED')
