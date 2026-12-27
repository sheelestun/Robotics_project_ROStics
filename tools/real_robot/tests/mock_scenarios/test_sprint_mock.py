#!/usr/bin/env python3
"""Closed-loop virtual-time mock of sprint_brake_core with Pixhawk inner speed loop and dry friction."""
import math
import sys
from types import SimpleNamespace

sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[2]))
from sprint_brake_core import SprintConfig, run_mission


class FakeNode:
    def __init__(self, th_stick=0.24, th_kin=0.20, k_acc=1.05, c_drag=0.35, yaw_drift=-0.05,
                 prearm_ok=True, lidar_clear0=5.0, obstacle_at_d=None, accel_max=1.0, decel_max=0.0):
        self.sim_t = 1000.0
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
        self.yaw_drift = yaw_drift  # rad/s natural rightward drift (negative = right) when rolling
        self.lidar_clear0 = lidar_clear0
        self.obstacle_at_d = obstacle_at_d
        self.accel_max = accel_max
        self.decel_max = decel_max

        # physical state
        self.x = 0.0
        self.y = 0.0
        self.theta_ccw = 0.0  # CCW heading in world; initial heading = 0 (world +x)
        self.v_phys = 0.0
        self.w_phys = 0.0  # CCW positive rad/s
        self.v_cmd_in = 0.0
        self.w_cmd_in = 0.0
        self.s_des_int = 0.0
        self.int_i = 0.0
        self.armed_calls = 0
        self.mode_calls = []
        self.hard_stop_count = 0
        self.sensor_accum = 0.0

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
        # simulate sensor publication at ~20 Hz (every 2 physics steps of 0.01)
        # inner Pixhawk AR_AttitudeControl speed loop when armed & mode 15
        if self.status.armed and self.status.mode == 15:
            # steering rate loop approx (get_steering_out_rate tracks desired yaw rate in rad/s NED -> physical CCW = -yaw_rate_ned)
            # cmd_vel angular.z w_cmd > 0 = CCW left -> desired CCW rate = w_cmd_in
            w_target_ccw = self.w_cmd_in
            self.w_phys += (w_target_ccw - self.w_phys) * min(1.0, dt / 0.25)

            # throttle controller: target_speed = v_cmd_in
            target_speed = self.v_cmd_in
            # accel/decel limit on _desired_speed (AR_AttitudeControl::get_desired_speed_accel_limited)
            rate = self.decel_max if (abs(target_speed) < abs(self.s_des_int) and self.decel_max > 0) else self.accel_max
            if abs(target_speed) < abs(self.s_des_int):
                step = min(abs(self.s_des_int - target_speed), rate * dt)
                self.s_des_int += math.copysign(step, target_speed - self.s_des_int)
            else:
                step = min(abs(target_speed - self.s_des_int), self.accel_max * dt)
                self.s_des_int += math.copysign(step, target_speed - self.s_des_int)

            if abs(target_speed) < 1e-6:
                # get_throttle_out_stop: decel ramp on desired_speed_limited, stop when <= 0.10 m/s -> throttle 0
                if abs(self.s_des_int) > 0.0:
                    step = min(abs(self.s_des_int), 1.0 * dt)
                    self.s_des_int -= math.copysign(step, self.s_des_int)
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
            thr = max(-0.75, min(0.75, thr))
            if not self.status.armed:
                thr = 0.0
        else:
            thr = 0.0
            self.s_des_int = 0.0
            self.int_i = 0.0
            self.w_phys *= max(0.0, 1.0 - dt * 5.0)

        # exact Coulomb (static/kinetic) + viscous friction plant for all throttle signs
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
                # would cross zero in this step: sticks if motor torque below static friction
                v_next = 0.0 if abs(a_motor) <= mu_s else a_motor * dt * 0.2
        self.v_phys = max(-0.2, min(2.0, v_next))

        # position & heading integration
        self.theta_ccw += self.w_phys * dt
        self.x += self.v_phys * math.cos(self.theta_ccw) * dt
        self.y += self.v_phys * math.sin(self.theta_ccw) * dt

        # yaw natural drift while rolling (dry friction asymmetry)
        drift = self.yaw_drift * min(1.0, abs(self.v_phys) / 0.08) if (self.status.armed and self.status.mode == 15) else 0.0
        self.theta_ccw += drift * dt

        # sensor updates at exact 20 Hz via accumulator
        self.sensor_accum += dt
        while self.sensor_accum >= 0.05 - 1e-9:
            self.sensor_accum -= 0.05
            self.px = self.x + 0.0004 * math.sin(self.sim_t * 7.3)
            self.py = self.y + 0.0004 * math.cos(self.sim_t * 5.1)
            self.pose_rx = self.sim_t
            self.v_real = max(0.0, abs(self.v_phys) + (0.001 * math.sin(self.sim_t * 11.0) if abs(self.v_phys) > 0.005 else 0.0))
            self.w_meas = self.w_phys + drift + 0.001 * math.sin(self.sim_t * 13.0)
            self.w_stamp = self.sim_t
            self.status_rx = self.sim_t
            self.front_clear_x = max(0.0, self.lidar_clear0 - self.x)
            if self.obstacle_at_d is not None:
                d_trig, new_obs = self.obstacle_at_d
                if self.x >= d_trig:
                    self.front_clear_x = min(self.front_clear_x, new_obs - (self.x - d_trig))
            self.scan_rx = self.sim_t

    def prearm(self):
        return 'true' if self.prearm_ok else 'false'

    def get_params(self, names):
        return {'ARMING_SKIPCHK': 0.0}

    def set_mode(self, m):
        self.status.mode = m
        self.mode_calls.append(m)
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
        self.hard_stop_count += 1

    def verify_hold_disarm(self, attempts=3, timeout_each=2.5):
        self.hard_stop()
        self.spin_for(0.05)
        return self.status.mode == 4 and not self.status.armed


def run_case(name, node, cfg):
    logs = []
    rep, samples = run_mission(node, cfg, log_fn=lambda s: logs.append(s))
    print(f"=== {name} ===")
    print('stop_reason:', rep.get('stop_reason'), 'hold_disarm:', rep.get('hold_disarm_verified'), 'skip_end:', rep.get('skip_end'))
    print('final_d:', rep.get('final_d_m'), 'in_zone:', rep.get('in_zone_when_hold_released'), 'notes:', rep.get('notes'))
    m = rep.get('metrics') or {}
    print('brake_s:', m.get('brake_s'), 'accel_s:', m.get('accel_s_from_first_stvor_to_full_stop'),
          'pts:', m.get('points_station2_total'), 'peak_v:', m.get('peak_speed_m_s'), 'mean_v:', m.get('mean_speed_first_stvor_to_stop_m_s'))
    print('milestones:', m.get('t_after_entry_to_dist_s'))
    for ln in logs[-8:]:
        print('  ', ln)
    assert rep.get('hold_disarm_verified') is True
    assert rep.get('skip_end') == 0.0
    assert node.status.mode == 4 and not node.status.armed
    return rep, samples


# 1. outer_pi normal: friction th_stick=0.24*... -> tunable realistic friction; lidar obstacle at 4.5 m ahead
rep1, s1 = run_case('outer_pi_sprint037', FakeNode(th_stick=0.26, th_kin=0.22, k_acc=1.1, c_drag=0.35, yaw_drift=-0.04, lidar_clear0=4.5),
                    SprintConfig(mode='outer_pi', sprint_speed=0.37, duration_max_s=30.0))
m1 = rep1['metrics']
assert rep1['stop_reason'] in ('station2_done', 'station2_done_outside_zone'), rep1['stop_reason']
assert m1['brake_s'] >= 1.0, m1
assert m1['points_braking'] == 4, m1
assert m1['points_sprint_bonus'] == 2, m1
assert m1['max_d_m'] < 2.95

# 2. outer_pi faster sprint target 0.45 m/s
rep2, s2 = run_case('outer_pi_sprint045', FakeNode(th_stick=0.26, th_kin=0.22, k_acc=1.1, c_drag=0.35, yaw_drift=-0.05, lidar_clear0=4.5),
                    SprintConfig(mode='outer_pi', sprint_speed=0.45, duration_max_s=30.0))
assert rep2['metrics']['points_braking'] == 4, rep2['metrics']

# 3. raw mode (linear.x = min(0.37, envelope)) baseline
rep3, s3 = run_case('raw_sprint037_baseline', FakeNode(th_stick=0.26, th_kin=0.22, k_acc=1.1, c_drag=0.35, yaw_drift=-0.05, lidar_clear0=4.5),
                    SprintConfig(mode='raw', sprint_speed=0.37, duration_max_s=30.0))

# 4. stall: huge static friction -> never moves, must stop via stall_no_progress
rep4, s4 = run_case('stall_guard', FakeNode(th_stick=5.0, th_kin=5.0, k_acc=1.1, c_drag=0.35, lidar_clear0=4.5),
                    SprintConfig(mode='outer_pi', duration_max_s=30.0, stall_start_after_s=3.0, stall_window_s=2.5))
assert rep4['stop_reason'] == 'stall_no_progress', rep4['stop_reason']

# 5. obstacle appears ahead during sprint -> must brake & stop safely
rep5, s5 = run_case('obstacle_guard', FakeNode(th_stick=0.26, th_kin=0.22, k_acc=1.1, c_drag=0.35, lidar_clear0=5.0, obstacle_at_d=(0.5, 0.55)),
                    SprintConfig(mode='outer_pi', duration_max_s=30.0))
assert 'obstacle' in rep5['stop_reason'] or rep5['final_d_m'] < 1.2, (rep5['stop_reason'], rep5['final_d_m'])

# 6. prearm never true -> never arms
node6 = FakeNode(prearm_ok=False)
rep6, s6 = run_case('prearm_false', node6, SprintConfig(wait_prearm_s=2.0))
assert node6.armed_calls == 0
assert rep6['hold_disarm_verified'] is True

print('ALL_SPRINT_MOCK_PASSED')
