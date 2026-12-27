"""Core state machine and scoring metrics for AutoRace 2026 station 2 (sprint + brake) on real robocar.

Pure Python + NumPy, no ROS imports.
"""
from dataclasses import dataclass, asdict
import json
import math

import numpy as np


@dataclass
class SprintConfig:
    sprint_speed: float = 0.37          # target ground speed in m/s during sprint cruise
    mode: str = 'outer_pi'              # 'outer_pi' (closed-loop ground speed) or 'raw' (linear.x = v_des)
    first_stvor_d: float = 0.16         # first stvor 16 cm after start line
    zone_start: float = 2.54            # 0.16 + 2.38 m
    zone_end: float = 2.90              # zone length 0.36 m
    brake_target: float = 2.70          # target stop position near center of [2.54, 2.90] zone
    accel_ramp: float = 1.6             # outer desired-speed ramp m/s^2
    kp_v: float = 2.4
    ki_v: float = 1.6
    integ_max: float = 0.7
    v_cmd_max: float = 1.35
    # stopping distance model for v_cmd == 0 (Pixhawk get_throttle_out_stop): s = v^2/(2*A) + v*T_lag
    brake_a_est: float = 0.55
    brake_t_lag: float = 0.40
    approach_v_cap: float = 0.18        # speed cap for re-approach hops if stopped short of zone
    max_brake_attempts: int = 3
    short_stop_still_s: float = 0.35    # stillness duration to declare settled before evaluating zone
    kp_psi: float = 2.0
    kd_psi: float = 0.4
    w_max_straight: float = 0.5
    hold_needed_s: float = 1.25         # hold duration inside zone before done (judge needs >=1.0 s; race.py uses 1.18)
    brake_hold_timeout_s: float = 4.5
    resume_after: bool = False
    resume_v_des: float = 0.15
    resume_time_s: float = 0.8
    resume_max_extra_d: float = 0.18
    duration_max_s: float = 35.0
    stall_window_s: float = 3.5
    stall_min_advance: float = 0.012
    stall_start_after_s: float = 4.0
    max_d_cap: float = 3.15
    max_abs_psi_deg: float = 25.0
    require_lidar: bool = True
    gate_enabled: bool = True           # wait (disarmed) until robot placed on a clear straight before prearm
    gate_hold_s: float = 1.0
    gate_timeout_s: float = 180.0
    min_front_clear_margin_m: float = 0.35
    obstacle_hard_min_m: float = 0.38
    obstacle_decel_est: float = 0.30
    obstacle_margin_m: float = 0.18
    wait_prearm_s: float = 35.0
    countdown_s: float = 3.0
    light_test: bool = False
    red_hold_s: float = 4.0             # armed stand time on red before switching yellow
    yellow_hold_s: float = 2.5          # stand time on yellow before switching green
    light_confirm_extra_s: float = 5.0  # extra wait for camera to confirm yellow
    green_wait_timeout_s: float = 10.0  # max wait in GREEN_WAIT for camera-confirmed green (never drives without green)
    light_roi_timeout_s: float = 90.0   # max wait disarmed for red light circle to appear in camera view


def compute_station1_metrics(samples, t_green_cmd_rel):
    if len(samples) < 2:
        return {'error': 'too_few_samples'}
    t = np.array([s['t'] for s in samples], dtype=float)
    x = np.array([s['x'] for s in samples], dtype=float)
    y = np.array([s['y'] for s in samples], dtype=float)
    cv = np.array([s['cmd_v'] for s in samples], dtype=float)
    cw = np.array([s['cmd_w'] for s in samples], dtype=float)
    d = np.array([s['d'] for s in samples], dtype=float)
    light = np.array([s.get('light', 'none') for s in samples])

    g_idx = np.flatnonzero(light == 'green')
    t_green_first_obs = float(t[g_idx[0]]) if g_idx.size else float('inf')
    waiting = t < t_green_first_obs

    light_set_before = sorted(set(light[waiting].tolist())) if np.any(waiting) else []
    lights_strict_ok = set(light_set_before) == {'red', 'yellow'}
    light_counts_before = {c: int(np.sum(light[waiting] == c)) for c in light_set_before} if np.any(waiting) else {}

    pos_exc = float(np.max(np.hypot(x[waiting] - x[0], y[waiting] - y[0]))) if np.any(waiting) else 0.0
    cmd_zero_ok = bool(np.all(np.abs(cv[waiting]) < 0.001) and np.all(np.abs(cw[waiting]) < 0.001)) if np.any(waiting) else False

    m_idx = np.flatnonzero(d >= 0.02)
    t_move_start = float(t[m_idx[0]]) if m_idx.size else float('inf')

    # score_trial.py exact: correct_start = set(light[waiting])=={'red','yellow'} and pos within .005 and cmd==0; light = 5 if correct_start and green < start
    correct_strict = lights_strict_ok and pos_exc <= 0.005 and cmd_zero_ok
    pts_strict = 5 if (correct_strict and np.isfinite(t_green_first_obs) and np.isfinite(t_move_start) and t_green_first_obs < t_move_start) else 0

    # physical check: never moved before green commanded, zero speed commands while waiting, green confirmed before moving
    no_green_label_before_cmd = True
    if t_green_cmd_rel is not None:
        before_cmd = t < t_green_cmd_rel
        no_green_label_before_cmd = not np.any(light[before_cmd] == 'green')
    phys_ok = cmd_zero_ok and pos_exc <= 0.01 and no_green_label_before_cmd and np.isfinite(t_green_first_obs) and np.isfinite(t_move_start) and t_green_first_obs < t_move_start
    pts_phys = 5 if phys_ok else 0

    return {
        'points_light_score_trial': pts_strict,
        'points_light_physical': pts_phys,
        'correct_start_strict': bool(correct_strict),
        'pos_excursion_before_green_m': round(pos_exc, 5),
        'cmd_zero_during_waiting': cmd_zero_ok,
        'light_labels_before_green': light_set_before,
        'light_counts_before_green': light_counts_before,
        'no_green_label_before_cmd': bool(no_green_label_before_cmd),
        't_green_cmd_s': round(t_green_cmd_rel, 3) if t_green_cmd_rel is not None else None,
        't_green_first_cam_obs_s': round(t_green_first_obs, 3) if np.isfinite(t_green_first_obs) else None,
        't_robot_moves_2cm_s': round(t_move_start, 3) if np.isfinite(t_move_start) else None,
        'reaction_from_green_cmd_to_move_s': round(t_move_start - t_green_cmd_rel, 3) if (t_green_cmd_rel is not None and np.isfinite(t_move_start)) else None,
        'reaction_from_cam_green_to_move_s': round(t_move_start - t_green_first_obs, 3) if (np.isfinite(t_green_first_obs) and np.isfinite(t_move_start)) else None,
    }


def compute_station2_metrics(samples, cfg):
    """Exact Trace.hold / score logic from tools/score_trial.py applied to recorded samples."""
    if len(samples) < 2:
        return {'error': 'too_few_samples'}
    t = np.array([s['t'] for s in samples], dtype=float)
    x = np.array([s['x'] for s in samples], dtype=float)
    y = np.array([s['y'] for s in samples], dtype=float)
    yaw = np.array([s['yaw'] for s in samples], dtype=float)
    v = np.array([s['v'] for s in samples], dtype=float)
    w = np.array([s['w'] for s in samples], dtype=float)
    cv = np.array([s['cmd_v'] for s in samples], dtype=float)
    cw = np.array([s['cmd_w'] for s in samples], dtype=float)
    d = np.array([s['d'] for s in samples], dtype=float)
    st = np.array([s['state'] for s in samples])

    entry_idx = np.flatnonzero((d >= cfg.first_stvor_d) & (st == 'SPRINT'))
    t_entry = float(t[entry_idx[0]]) if entry_idx.size else float('inf')
    after = t_entry if np.isfinite(t_entry) else -1.0

    still = (np.abs(v) < 0.009) & (np.abs(w) < 0.03) & (np.abs(cv) < 0.001) & (np.abs(cw) < 0.001)
    active = (d >= cfg.zone_start) & (d <= cfg.zone_end) & still & (t > after)
    edges = np.diff(np.r_[False, active, False].astype(int))
    best = (0.0, float('inf'))
    for i, end in zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)):
        span = slice(i, end)
        if np.ptp(x[span]) > 0.003 or np.ptp(y[span]) > 0.003:
            continue
        if np.ptp(np.unwrap(yaw[span])) > 0.02:
            continue
        elapsed = float(t[end - 1] - t[i])
        if elapsed > best[0]:
            best = elapsed, float(t[i])

    # 1) Physical judge metric: continuous low-speed rest inside zone without >1 cm travel over span
    best_phys = (0.0, float('inf'))
    for i, end in zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)):
        s = i
        while s < end and np.ptp(d[s:end]) > 0.01:
            s += 1
        if s < end:
            elapsed = float(t[end - 1] - t[s])
            if elapsed > best_phys[0]:
                best_phys = (elapsed, float(t[s]))

    # 2) Exact repo tools/score_trial.py Trace.hold replay metric (ptp x,y <= 3 mm over whole contiguous run)
    phys_s, phys_time = best_phys
    phys_accel = phys_time - t_entry if np.isfinite(phys_time) and np.isfinite(t_entry) else float('inf')
    p_brk = 4 if phys_s >= 1.0 else 0
    p_spr = 2 if (phys_s >= 1.0 and phys_accel <= 12.0) else 0

    rep_brake_s, rep_brake_time = best
    rep_accel = rep_brake_time - t_entry if np.isfinite(rep_brake_time) and np.isfinite(t_entry) else float('inf')
    r_brk = 4 if rep_brake_s >= 1.0 else 0
    r_spr = 2 if (rep_brake_s >= 1.0 and rep_accel <= 12.0) else 0

    t_from_start_to_entry = round(t_entry, 4) if np.isfinite(t_entry) else None
    milestones = {}
    for mark in (0.5, 1.0, 1.5, 2.0, 2.38, 2.54):
        if np.isfinite(t_entry):
            idx = np.flatnonzero((d >= mark) & (t >= t_entry))
            milestones[f'{mark:.2f}m'] = round(float(t[idx[0]] - t_entry), 3) if idx.size else None
        else:
            milestones[f'{mark:.2f}m'] = None

    mean_v = None
    if np.isfinite(t_entry) and np.isfinite(phys_accel) and phys_accel > 0.05:
        sel = (t >= t_entry) & (t <= t_entry + phys_accel)
        if np.any(sel):
            mean_v = round(float(np.mean(v[sel])), 4)

    return {
        'brake_s': round(phys_s, 4),
        'accel_s_from_first_stvor_to_full_stop': round(phys_accel, 4) if np.isfinite(phys_accel) else None,
        't_from_start_to_first_stvor_s': t_from_start_to_entry,
        'points_braking': p_brk,
        'points_sprint_bonus': p_spr,
        'points_station2_total': p_brk + p_spr,
        'sim_replay_ptp3mm': {
            'brake_s': round(rep_brake_s, 4),
            'accel_s': round(rep_accel, 4) if np.isfinite(rep_accel) else None,
            'points_station2_total': r_brk + r_spr,
        },
        't_after_entry_to_dist_s': milestones,
        'peak_speed_m_s': round(float(np.max(v)), 4),
        'mean_speed_first_stvor_to_stop_m_s': mean_v,
        'max_d_m': round(float(np.max(d)), 4),
        'final_d_m': round(float(d[-1]), 4),
    }


def run_mission(node, cfg, log_fn=None):
    if log_fn is None:
        log_fn = lambda msg: print(msg, flush=True)

    report = {'config': asdict(cfg), 'notes': [], 'state_log': []}
    samples = []
    t0 = None

    def rel_now():
        return node.now() - t0 if t0 is not None else 0.0

    def mark_state(st, d=None, extra=''):
        entry = {'state': st, 't': round(rel_now(), 4), 'd': round(d, 4) if d is not None else None, 'extra': extra}
        report['state_log'].append(entry)
        log_fn(f"STATE {st} t={entry['t']:.2f}s d={entry['d']} {extra}")

    try:
        if not node.verify_hold_disarm(attempts=3, timeout_each=2.5):
            raise RuntimeError('Initial Hold/Disarm not verified')
        ps = node.get_params(['ARMING_SKIPCHK'])
        if not ps or ps.get('ARMING_SKIPCHK') != 0:
            raise RuntimeError(f'ARMING_SKIPCHK unexpected {ps} — refusing to move')

        tw = node.now()
        last_wl = -10.0
        st_p = node.prearm()
        while st_p != 'true' and node.now() - tw < cfg.wait_prearm_s:
            if node.now() - last_wl >= 2.0:
                last_wl = node.now()
                log_fn(f"WAITING_PREARM elapsed={node.now()-tw:.1f}s state={st_p}")
            node.spin_for(0.5)
            st_p = node.prearm()
        if st_p != 'true':
            raise RuntimeError(f'prearm not true after {cfg.wait_prearm_s:.0f}s (last={st_p})')
        log_fn('PREARM_TRUE with ARMING_SKIPCHK=0')

        min_front_needed = cfg.brake_target + cfg.min_front_clear_margin_m
        if cfg.gate_enabled and (cfg.require_lidar or node.front_clear_x is not None):
            tg = node.now()
            gate_ok_since = None
            last_glog = -10.0
            while True:
                node.spin_for(0.05)
                now = node.now()
                front = node.front_clear_x
                fresh = front is not None and (now - node.scan_rx) < 0.6
                ok_g = fresh and front >= min_front_needed
                if ok_g:
                    if gate_ok_since is None:
                        gate_ok_since = now
                    elif now - gate_ok_since >= cfg.gate_hold_s:
                        break
                else:
                    gate_ok_since = None
                if now - last_glog >= 2.0:
                    last_glog = now
                    fx_s = f'{front:.3f}' if front is not None else 'NA'
                    log_fn(f'WAITING_START_GATE t={now-tg:.1f}s front={fx_s} m (place robot on clear straight with front >= {min_front_needed:.2f} m)')
                if now - tg > cfg.gate_timeout_s:
                    raise RuntimeError(f'start gate timeout after {cfg.gate_timeout_s:.0f}s')
        elif cfg.require_lidar or node.front_clear_x is not None:
            if node.front_clear_x is None or (node.now() - node.scan_rx) > 0.6:
                raise RuntimeError('lidar scan missing/stale before arm')

        if cfg.require_lidar or node.front_clear_x is not None:
            log_fn(f'START_FRONT_CLEAR_X={node.front_clear_x:.3f} m (need >= {min_front_needed:.3f} m)')
            if node.front_clear_x < min_front_needed:
                raise RuntimeError(f'front clearance {node.front_clear_x:.3f} m < required {min_front_needed:.3f} m')

        if cfg.light_test:
            if not node.set_light_color('red'):
                raise RuntimeError('failed to command red on laptop traffic light')
            log_fn(f'LIGHT_COMMANDED red — place laptop with red circle visible to robot camera (up to {cfg.light_roi_timeout_s:.0f}s, robot still disarmed)')
            tc = node.now()
            cal = None
            last_c_log = -10.0
            while cal is None and (node.now() - tc) < cfg.light_roi_timeout_s:
                cal = node.calibrate_light_roi(timeout_s=1.5)
                if cal is not None:
                    break
                node.spin_for(0.1)
                if node.now() - last_c_log >= 4.0:
                    last_c_log = node.now()
                    log_fn(f'WAITING_RED_CIRCLE_VISIBLE elapsed={node.now()-tc:.1f}s (robot still disarmed)')
                if node.status is not None and node.status.armed:
                    raise RuntimeError('robot unexpectedly armed during light placement wait')
            if not cal:
                raise RuntimeError('laptop red traffic light circle not visible in robot camera — check placement/angle')
            report['light_roi'] = cal
            log_fn(f'LIGHT_ROI_CALIBRATED {cal}')
            node.spin_for(0.4)

        bias_vals = []
        tb = node.now()
        while node.now() - tb < 1.0:
            node.spin_for(0.02)
            bias_vals.append(node.w_meas)
        w_bias = float(sum(bias_vals) / max(1, len(bias_vals)))

        cd_left = cfg.countdown_s
        while cd_left > 0:
            log_fn(f'COUNTDOWN {int(math.ceil(cd_left))}')
            step = min(1.0, cd_left)
            t_step = node.now()
            while node.now() - t_step < step:
                node.spin_for(0.02)
                if cfg.require_lidar:
                    fx = node.front_clear_x
                    if fx is None or (node.now() - node.scan_rx) > 0.6 or fx < min_front_needed:
                        raise RuntimeError(f'front clearance lost during countdown ({fx}) — abort before arm')
            cd_left -= step
            if node.prearm() != 'true':
                raise RuntimeError('prearm lost during countdown — aborting before arm')

        ps = node.get_params(['ARMING_SKIPCHK'])
        if not ps or ps.get('ARMING_SKIPCHK') != 0:
            raise RuntimeError('ARMING_SKIPCHK changed — abort')

        if not node.set_mode(15):
            raise RuntimeError('Failed switch to Guided')
        if node.prearm() != 'true':
            raise RuntimeError('prearm not true in Guided')
        if not node.set_arm(True):
            raise RuntimeError('arm_motors(true) returned false')
        ta = node.now()
        while node.now() - ta < 1.5:
            node.spin_for(0.02)
            if node.status and node.status.armed and node.status.mode == 15:
                break
        if not node.status or not node.status.armed or node.status.mode != 15:
            raise RuntimeError('Guided+armed not confirmed after arm request')

        tp = node.now()
        while node.now() - tp < 1.0:
            node.spin_for(0.02)
            if node.px is not None and node.py is not None and (node.now() - node.pose_rx) < 0.3:
                break
        if node.px is None or node.py is None:
            raise RuntimeError('no pose before mission start')

        x0, y0 = node.px, node.py
        t0 = node.now()
        t_green_cmd_rel = None
        yellow_cam_seen = False
        sprint_clock_t0 = t0
        sprint_start_rel = 0.0
        if cfg.light_test:
            state = 'RED_HOLD'
            state_enter_t = t0
            mark_state('RED_HOLD', 0.0, 'armed standing on red, STOP=(0,0)')
        else:
            state = 'SPRINT'
            mark_state('SPRINT', 0.0, f'mode={cfg.mode} sprint={cfg.sprint_speed}')

        psi = 0.0
        last_w_stamp = None
        v_real_f = 0.0
        integ_v = 0.0
        prev_iter_t = t0
        v_des_cur = 0.0
        v_target_state = cfg.sprint_speed
        still_seg_start_idx = None
        still_since = None
        state_enter_t = t0 if not cfg.light_test else state_enter_t
        brake_attempts = 1
        obs_brake_since = None
        d_history = []
        stop_reason = 'completed'
        last_log = -1.0

        def guard_check(now):
            st = node.status
            if st is None or (now - node.status_rx) > 1.2 or not st.armed or st.mode != 15 or list(st.failsafe):
                return f'status_guard armed={st.armed if st else None} mode={st.mode if st else None} fs={list(st.failsafe) if st else None}'
            if node.px is None or node.py is None or (now - node.pose_rx) > 0.6:
                return 'pose_stale'
            an = node.accel_norm
            if an is not None and (an < 4.5 or an > 20.0 or node.gyro_xy > 6.0):
                return f'imu_tilt accel={an:.2f} gyro={node.gyro_xy:.2f}'
            return None

        def outer_pi_v_cmd(v_des, v_meas, dt):
            nonlocal integ_v
            err_v = v_des - v_meas
            u_unsat = cfg.kp_v * err_v + integ_v
            v_cmd = max(0.0, min(cfg.v_cmd_max, u_unsat))
            if (v_cmd < cfg.v_cmd_max or err_v < 0.0) and (v_cmd > 0.0 or err_v > 0.0):
                integ_v = max(0.0, min(cfg.integ_max, integ_v + cfg.ki_v * err_v * dt))
            elif v_cmd == 0.0 and err_v < 0.0:
                integ_v = max(0.0, min(cfg.integ_max, integ_v + cfg.ki_v * err_v * dt))
            return v_cmd

        while True:
            node.drain()
            node.spin_for(0.015)
            now = node.now()
            dt_loop = max(0.001, min(0.2, now - prev_iter_t))
            prev_iter_t = now
            t_rel = now - t0
            d = math.hypot(node.px - x0, node.py - y0)

            st_w = node.w_stamp
            if st_w is not None and st_w != last_w_stamp:
                if last_w_stamp is not None:
                    dt_w = st_w - last_w_stamp
                    if 0.0 < dt_w < 0.5:
                        psi += (node.w_meas - w_bias) * dt_w
                last_w_stamp = st_w

            v_raw = float(node.v_real)
            v_real_f = v_raw if t_rel < 0.08 else (0.65 * v_real_f + 0.35 * v_raw)

            g = guard_check(now)
            if g:
                stop_reason = 'guard_' + g
                break
            if d > cfg.max_d_cap:
                stop_reason = f'max_d_cap({d:.3f})'
                break
            if abs(math.degrees(psi)) > cfg.max_abs_psi_deg:
                stop_reason = f'heading_bound({math.degrees(psi):.1f}deg)'
                break
            if (now - sprint_clock_t0) > cfg.duration_max_s:
                stop_reason = 'duration_max_timeout'
                break

            front_x = node.front_clear_x
            lidar_ok = (front_x is not None) and ((now - node.scan_rx) < 0.6)
            if cfg.require_lidar and not lidar_ok:
                stop_reason = 'lidar_stale_during_motion'
                break
            stop_for_obstacle = False
            if lidar_ok and state in ('SPRINT', 'RESUME'):
                d_stop_req = (v_real_f * v_real_f) / (2.0 * cfg.obstacle_decel_est) + cfg.obstacle_margin_m
                if front_x < cfg.obstacle_hard_min_m or front_x < d_stop_req:
                    if front_x < cfg.obstacle_hard_min_m:
                        stop_reason = f'obstacle_close({front_x:.2f}m)'
                        break
                    stop_for_obstacle = True
                    if obs_brake_since is None:
                        obs_brake_since = now
                    elif now - obs_brake_since > 1.0:
                        stop_reason = f'obstacle_guard_hold({front_x:.2f}m)'
                        break
                else:
                    obs_brake_since = None

            v_des = 0.0
            v_cmd = 0.0
            w_cmd = 0.0
            w_steer = max(-cfg.w_max_straight, min(cfg.w_max_straight, -(cfg.kp_psi * psi + cfg.kd_psi * (node.w_meas - w_bias))))

            l_col = 'none'
            obs_age = 0.0
            if cfg.light_test:
                obs_l = node.get_light_observation()
                l_col = obs_l['color'] if obs_l else 'unknown'
                obs_age = (now - obs_l['ts']) if (obs_l and obs_l.get('ts') is not None) else 99.0

            if state in ('RED_HOLD', 'YELLOW_HOLD', 'GREEN_WAIT'):
                v_cmd = 0.0
                w_cmd = 0.0
                v_des = 0.0
                if obs_age > 0.5:
                    stop_reason = 'light_camera_stale'
                    break
                if cfg.require_lidar and front_x is not None and front_x < min_front_needed:
                    stop_reason = f'obstacle_in_corridor_while_waiting({front_x:.2f}m)'
                    break

                if state == 'RED_HOLD':
                    if d > 0.03:
                        stop_reason = 'false_start_motion_in_red'
                        break
                    if now - state_enter_t >= cfg.red_hold_s:
                        if not node.set_light_color('yellow'):
                            raise RuntimeError('failed to command yellow on laptop')
                        state = 'YELLOW_HOLD'
                        state_enter_t = now
                        mark_state('YELLOW_HOLD', d, 'commanded yellow, still STOP')

                elif state == 'YELLOW_HOLD':
                    if l_col == 'yellow':
                        yellow_cam_seen = True
                    if d > 0.03:
                        stop_reason = 'false_start_motion_in_yellow'
                        break
                    if now - state_enter_t >= cfg.yellow_hold_s and yellow_cam_seen:
                        if not node.set_light_color('green'):
                            raise RuntimeError('failed to command green on laptop')
                        t_green_cmd_rel = t_rel
                        state = 'GREEN_WAIT'
                        state_enter_t = now
                        mark_state('GREEN_WAIT', d, 'commanded green, waiting camera green while STOP')
                    elif now - state_enter_t > (cfg.yellow_hold_s + cfg.light_confirm_extra_s):
                        stop_reason = 'yellow_not_confirmed_on_camera'
                        break

                elif state == 'GREEN_WAIT':
                    if l_col == 'green' and obs_age < 0.3:
                        state = 'SPRINT'
                        state_enter_t = now
                        sprint_clock_t0 = now
                        sprint_start_rel = t_rel
                        v_des_cur = 0.0
                        integ_v = 0.0
                        d_history = []
                        mark_state('SPRINT', d, f'camera confirmed green at t_rel={t_rel:.2f}s')
                    else:
                        if d > 0.03:
                            stop_reason = 'false_start_motion_before_green_confirmed'
                            break
                        if now - state_enter_t > cfg.green_wait_timeout_s:
                            stop_reason = 'green_not_detected_timeout'
                            break

            elif state == 'SPRINT':
                # ramp target desired speed smoothly
                v_des = min(v_target_state, v_des_cur + cfg.accel_ramp * dt_loop)
                v_des_cur = v_des
                if cfg.mode == 'raw':
                    v_cmd = max(0.0, min(cfg.v_cmd_max, v_des))
                else:
                    v_cmd = outer_pi_v_cmd(v_des, v_real_f, dt_loop)
                w_cmd = w_steer

                # dynamic stopping-distance trigger to land on brake_target center
                s_stop_est = (v_real_f * v_real_f) / (2.0 * cfg.brake_a_est) + v_real_f * cfg.brake_t_lag
                predicted_stop_d = d + s_stop_est
                trigger_brake = (d >= 0.3 and predicted_stop_d >= cfg.brake_target) or (d >= cfg.zone_end - 0.06)

                d_history.append((now, d))
                d_history = [(tt, dd) for (tt, dd) in d_history if now - tt <= cfg.stall_window_s + 0.2]
                if now - state_enter_t > cfg.stall_start_after_s and not stop_for_obstacle:
                    recent = [dd for (tt, dd) in d_history if now - tt <= cfg.stall_window_s]
                    if recent and (max(recent) - min(recent)) < cfg.stall_min_advance:
                        stop_reason = 'stall_no_progress'
                        break

                if stop_for_obstacle:
                    v_cmd = 0.0
                    w_cmd = 0.0
                    v_des_cur = 0.0
                elif trigger_brake:
                    state = 'BRAKE_HOLD'
                    state_enter_t = now
                    still_since = None
                    still_seg_start_idx = None
                    v_cmd = 0.0
                    w_cmd = 0.0
                    mark_state('BRAKE_HOLD', d, f'attempt={brake_attempts} v_at_brake={v_real_f:.3f} pred_stop={predicted_stop_d:.3f}')

            elif state == 'BRAKE_HOLD':
                # exact STOP command so Pixhawk get_throttle_out_stop runs (requires is_zero(target_speed))
                v_cmd = 0.0
                w_cmd = 0.0
                v_des = 0.0
                v_des_cur = 0.0
                integ_v = 0.0
                # race.py stopped definition: low speed held continuously (immune to EKF micro-drift)
                stopped = abs(v_raw) < 0.009 and abs(node.w_meas) < 0.03
                if stopped:
                    if still_since is None:
                        still_since = now
                else:
                    still_since = None

                still_dur = (now - still_since) if still_since is not None else 0.0
                # short stop outside zone -> re-approach after 0.5 s settled
                if still_dur >= 0.5 and d < cfg.zone_start:
                    if brake_attempts < cfg.max_brake_attempts:
                        brake_attempts += 1
                        v_target_state = min(cfg.sprint_speed, cfg.approach_v_cap)
                        v_des_cur = 0.0
                        d_history = []
                        state = 'SPRINT'
                        state_enter_t = now
                        still_since = None
                        mark_state('SPRINT', d, f're-approach attempt={brake_attempts} (was short at {d:.3f})')
                    else:
                        stop_reason = 'short_of_zone_final'
                        break
                elif still_dur >= 0.4 and d > cfg.zone_end:
                    stop_reason = 'overshot_zone'
                    break
                elif still_dur >= cfg.hold_needed_s and (cfg.zone_start <= d <= cfg.zone_end):
                    in_zone = (cfg.zone_start <= d <= cfg.zone_end)
                    report['in_zone_when_hold_released'] = in_zone
                    report['d_at_hold_release'] = round(d, 4)
                    if cfg.resume_after and in_zone and (not lidar_ok or front_x > 0.9):
                        state = 'RESUME'
                        state_enter_t = now
                        resume_max_d = d + cfg.resume_max_extra_d
                        mark_state('RESUME', d, 'self-resume after stop')
                    else:
                        stop_reason = 'station2_done' if in_zone else 'station2_done_outside_zone'
                        break
                    if (now - state_enter_t) > cfg.brake_hold_timeout_s:
                        stop_reason = 'brake_hold_timeout'
                        break

            elif state == 'RESUME':
                v_des = cfg.resume_v_des
                v_cmd = outer_pi_v_cmd(v_des, v_real_f, dt_loop)
                w_cmd = w_steer
                if stop_for_obstacle or now - state_enter_t >= cfg.resume_time_s or d >= resume_max_d:
                    stop_reason = 'station2_done_with_resume'
                    break

            samples.append({
                't': t_rel, 'x': float(node.px), 'y': float(node.py), 'yaw': float(psi),
                'v': v_raw, 'w': float(node.w_meas), 'cmd_v': float(v_cmd), 'cmd_w': float(w_cmd),
                'd': d, 'v_des': float(v_des), 'state': state, 'light': l_col,
            })

            node.send_twist(v_cmd, w_cmd)

            if t_rel - last_log >= 0.25:
                last_log = t_rel
                fx_s = f'{front_x:.2f}' if front_x is not None else 'NA'
                log_fn(f"{state} t={t_rel:5.2f}s d={d:.3f} v={v_raw:.3f} v_des={v_des:.3f} vc={v_cmd:.3f} psi={math.degrees(psi):+.1f}deg w={w_cmd:+.3f} front={fx_s}")

        tb2 = node.now()
        while node.now() - tb2 < 0.25:
            node.send_twist(0.0, 0.0)
            node.spin_for(0.02)
        node.hard_stop()
        node.spin_for(0.3)
        ok_hd = node.verify_hold_disarm(attempts=3, timeout_each=2.0)
        report['hold_disarm_verified'] = ok_hd
        report['stop_reason'] = stop_reason
        report['drive_wall_time_s'] = round(rel_now(), 3)
        report['final_d_m'] = round(math.hypot(node.px - x0, node.py - y0), 4) if node.px is not None else None
        report['final_psi_deg'] = round(math.degrees(psi), 2)
        report['w_bias'] = round(w_bias, 5)
        report['brake_attempts'] = brake_attempts
        report['metrics'] = compute_station2_metrics(samples, cfg)
        if report['metrics'] and 't_from_start_to_first_stvor_s' in report['metrics']:
            v_fs = report['metrics']['t_from_start_to_first_stvor_s']
            report['metrics']['t_from_sprint_start_to_first_stvor_s'] = round(v_fs - sprint_start_rel, 4) if v_fs is not None else None
        report['metrics']['sprint_start_t_rel_s'] = round(sprint_start_rel, 4)
        if cfg.light_test:
            report['station1'] = compute_station1_metrics(samples, t_green_cmd_rel)
            report['total_points_light_plus_station2_physical'] = report['station1']['points_light_physical'] + report['metrics']['points_station2_total']
            log_fn('STATION1_RESULT ' + json.dumps(report['station1'], ensure_ascii=False))
        report['samples_count'] = len(samples)
        return report, samples

    except Exception as e:
        report['notes'].append(f'Error: {type(e).__name__}: {e}')
        report['stop_reason'] = 'exception'
        log_fn(f'ERROR_OCCURRED {type(e).__name__}: {e}')
        try:
            node.hard_stop()
        except Exception:
            pass
        report['hold_disarm_verified'] = node.verify_hold_disarm(attempts=3, timeout_each=2.0)
        report['metrics'] = compute_station2_metrics(samples, cfg) if samples else None
        return report, samples
    finally:
        try:
            if not report.get('hold_disarm_verified'):
                report['hold_disarm_verified'] = node.verify_hold_disarm(attempts=3, timeout_each=2.0)
        except Exception:
            pass
        try:
            ps = node.get_params(['ARMING_SKIPCHK'])
            report['skip_end'] = ps['ARMING_SKIPCHK'] if ps and 'ARMING_SKIPCHK' in ps else None
        except Exception:
            report['skip_end'] = None
        try:
            node.hard_stop()
        except Exception:
            pass
        if cfg.light_test:
            try:
                node.set_light_color('off')
            except Exception:
                pass
