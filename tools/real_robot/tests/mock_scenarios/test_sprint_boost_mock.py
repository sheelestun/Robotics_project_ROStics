#!/usr/bin/env python3
import math
import sys
from types import SimpleNamespace

sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[2]))
from sprint_brake_core import SprintConfig, run_mission


class FakeNode:
    def __init__(self, th_stick=0.32, th_kin=0.28, k_acc=2.4, c_drag=1.0, yaw_drift=-0.04,
                 prearm_ok=True, lidar_clear0=4.5, accel_max=2.0, decel_max=2.5,
                 move_to_clear_at_t=None, obstacle_drop_at=None):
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
        self.yaw_drift = yaw_drift
        self.lidar_clear0 = lidar_clear0
        self.accel_max = accel_max
        self.decel_max = decel_max
        self.move_to_clear_at_t = move_to_clear_at_t  # simulated time at which Gleb moves robot to clear spot
        self.obstacle_drop_at = obstacle_drop_at  # simulated time at which obstacle appears at 1.0 m ahead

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
        self.lidar_effective0 = lidar_clear0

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
        if self.move_to_clear_at_t is not None and self.sim_t >= self.move_to_clear_at_t and not self.status.armed:
            # Gleb picks up robot once and places it at a clear start position: reset position/heading, far lidar
            self.move_to_clear_at_t = None
            self.x = 0.0
            self.y = 0.0
            self.theta_ccw = 0.0
            self.v_phys = 0.0
            self.w_phys = 0.0
            self.lidar_effective0 = 4.5

        if self.status.armed and self.status.mode == 15:
            self.w_phys += (self.w_cmd_in - self.w_phys) * min(1.0, dt / 0.25)
            target_speed = self.v_cmd_in
            if abs(target_speed) < abs(self.s_des_int):
                rate = self.decel_max if self.decel_max > 0 else self.accel_max
            else:
                rate = self.accel_max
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
            thr = max(-0.75, min(0.75, thr))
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

        self.theta_ccw += self.w_phys * dt
        self.x += self.v_phys * math.cos(self.theta_ccw) * dt
        self.y += self.v_phys * math.sin(self.theta_ccw) * dt
        drift = self.yaw_drift * min(1.0, abs(self.v_phys) / 0.08) if (self.status.armed and self.status.mode == 15) else 0.0
        self.theta_ccw += drift * dt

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
            front = max(0.0, self.lidar_effective0 - self.x)
            if self.obstacle_drop_at is not None and self.sim_t >= self.obstacle_drop_at:
                front = min(front, 1.0)
            self.front_clear_x = front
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

    def verify_hold_disarm(self, attempts=3, timeout_each=2.5):
        self.hard_stop()
        self.spin_for(0.05)
        return self.status.mode == 4 and not self.status.armed


def run_case(name, node, cfg):
    logs = []
    rep, samples = run_mission(node, cfg, log_fn=lambda s: logs.append(s))
    m = rep.get('metrics') or {}
    print(f"=== {name} ===")
    print('stop_reason:', rep.get('stop_reason'), 'hold_disarm:', rep.get('hold_disarm_verified'), 'skip_end:', rep.get('skip_end'))
    print('final_d:', rep.get('final_d_m'), 'in_zone:', rep.get('in_zone_when_hold_released'),
          'brake_attempts:', rep.get('brake_attempts'), 'armed_calls:', node.armed_calls)
    print('brake_s:', m.get('brake_s'), 'accel_s:', m.get('accel_s_from_first_stvor_to_full_stop'),
          'pts:', m.get('points_station2_total'), 'peak_v:', m.get('peak_speed_m_s'), 'mean_v:', m.get('mean_speed_first_stvor_to_stop_m_s'))
    for ln in [l for l in logs if l.startswith('STATE')][-6:]:
        print(' ', ln)
    assert rep.get('hold_disarm_verified') is True
    assert rep.get('skip_end') == 0.0
    assert node.status.mode == 4 and not node.status.armed
    return rep, samples


# 1. Gate: robot starts near obstacle (0.8m lidar), never arms for 4s; Gleb moves it to clear floor at t=+4s -> gate passes -> runs at 0.50 m/s
n1 = FakeNode(lidar_clear0=0.8, move_to_clear_at_t=1004.0, accel_max=2.0, decel_max=2.5)
rep1, _ = run_case('boost_050_with_gate_move', n1, SprintConfig(mode='outer_pi', sprint_speed=0.50, gate_timeout_s=30.0))
assert n1.armed_calls == 1
assert rep1['stop_reason'] in ('station2_done', 'station2_done_outside_zone'), rep1['stop_reason']
assert rep1['metrics']['points_braking'] == 4, rep1['metrics']
print('boost 0.50 station2 points:', rep1['metrics']['points_station2_total'], 'sprint bonus:', rep1['metrics']['points_sprint_bonus'])

# 2. Gate timeout: robot never moved from near obstacle -> never arms
n2 = FakeNode(lidar_clear0=0.8)
rep2, _ = run_case('gate_timeout_never_arms', n2, SprintConfig(gate_timeout_s=5.0))
assert n2.armed_calls == 0
assert rep2['hold_disarm_verified'] is True

# 3. Obstacle appears during countdown -> abort before arm
# countdown starts after gate(1s)+prearm(~0)+bias(1s) ~2.2s after start; drop obstacle at t=+2.5s
n3 = FakeNode(lidar_clear0=4.5, obstacle_drop_at=1002.6)
rep3, _ = run_case('countdown_obstacle_abort', n3, SprintConfig(countdown_s=3.0))
assert n3.armed_calls == 0, n3.armed_calls
assert rep3['hold_disarm_verified'] is True

# 4. Direct boost 0.50 without gate from clean start
n4 = FakeNode(lidar_clear0=4.5, accel_max=2.0, decel_max=2.5)
rep4, _ = run_case('boost_050_direct', n4, SprintConfig(mode='outer_pi', sprint_speed=0.50, gate_enabled=False))
print('ALL_BOOST_MOCK_DONE')
