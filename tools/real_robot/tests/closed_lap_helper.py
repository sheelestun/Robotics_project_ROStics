"""Kinematic closed-loop full-course helper for offline tests (pure Python/NumPy, no ROS)."""
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
FC_DIR = REPO_ROOT / 'tools' / 'real_robot' / 'full_course'
for p in (str(FC_DIR), str(REPO_ROOT / 'tools')):
    if p not in sys.path:
        sys.path.insert(0, p)

from score_trial import Trace, score as judge_score
from lane_course import course
from lane_course.race import Race, Speeds, STOP
from lane_course.observations import Perception
import track_full_core as core
from block_avoid import BlockAvoider

AMIN, AINC, NR = -3.12, 0.0122, 513
ANG = AMIN + np.arange(NR) * AINC
DIRX, DIRY = -np.cos(ANG), -np.sin(ANG)


def raycast_scan(px, py, yaw, rects, rng, sigma=0.006):
    ox = px - 0.13 * math.cos(yaw)
    oy = py - 0.13 * math.sin(yaw)
    c, s = math.cos(yaw), math.sin(yaw)
    wx_d = c * DIRX - s * DIRY
    wy_d = s * DIRX + c * DIRY
    best_r = np.full(NR, np.inf)
    for (cx, cy, sx, sy) in rects:
        with np.errstate(divide='ignore', invalid='ignore'):
            t1 = (cx - sx / 2 - ox) / wx_d
            t2 = (cx + sx / 2 - ox) / wx_d
            t3 = (cy - sy / 2 - oy) / wy_d
            t4 = (cy + sy / 2 - oy) / wy_d
        tn = np.maximum(np.minimum(t1, t2), np.minimum(t3, t4))
        tf = np.minimum(np.maximum(t1, t2), np.maximum(t3, t4))
        hit = (tn <= tf) & (tf > 0) & (tn > 0)
        best_r = np.minimum(best_r, np.where(hit, np.where(tn >= 0.0, tn, tf), np.inf))
    r = best_r + rng.normal(0.0, sigma, NR)
    valid = np.isfinite(r) & (r >= 0.12) & (r <= 12.0)
    return np.column_stack((-0.13 - r[valid] * np.cos(ANG[valid]), -r[valid] * np.sin(ANG[valid])))


def run_lap(first, occupied, pivot_off=True, seed=11, max_t=255.0):
    rng = np.random.default_rng(seed)
    cfg = core.FullCourseConfig()
    cfg.start_s0 = 0.0
    yl, yr = 1.532, 1.908
    ys = (yl, yr, yl) if first == 'left' else (yr, yl, yr)
    blocks = [((-0.19, -0.68, -1.17)[i], ys[i], 0.085, 0.18) for i in range(3)]
    occ_b = (course.BAY_X[occupied], course.PARK_Y, 0.12, 0.18)
    rects = blocks + [occ_b]
    gate_flag, gate_post = (-1.02, -0.983, 0.04, 0.16), (-1.02, -0.65, 0.04, 0.08)

    race = Race(Speeds(sprint=cfg.speed_sprint, cruise=cfg.speed_cruise,
                       zigzag=min(cfg.speed_zigzag, 0.14), slalom=min(cfg.speed_slalom, 0.14),
                       parking=cfg.speed_parking))
    percep = Perception()
    av = BlockAvoider()

    px, py = course.START[0], course.START[1]
    yaw = 0.0
    v = 0.0
    w = 0.0
    v_cmd_prev = 0.0
    v_des_cur = 0.0
    integ_v = 0.0
    v_meas_f = 0.0
    w_chk = 0.0
    dt = 0.05
    state_enter_t = 0.0
    last_state = race.state
    t = 0.0
    t_green = 4.0
    gate_open_sim = False
    gate_hold_start = None
    fail = None
    pivots_rw = 0.0
    seen_states = []
    rec = {k: [] for k in ('x', 'y', 'yaw', 'v', 'w', 'cmd_v', 'cmd_w', 'light', 'gate')}

    while t < max_t:
        now = t
        if race.state not in seen_states:
            seen_states.append(race.state)
        light = 'green' if t >= t_green else ('yellow' if t >= t_green - 1.5 else 'red')
        if race.state != last_state:
            last_state = race.state
            state_enter_t = now
            integ_v = 0.0
            v_des_cur = 0.0

        cur_rects = rects + ([gate_post] if gate_open_sim else [gate_flag, gate_post])
        pts_base = raycast_scan(px, py, yaw, cur_rects, rng)
        percep.scan(pts_base, (px + rng.uniform(-0.006, 0.006), py + rng.uniform(-0.006, 0.006), yaw))
        percep.scene.green = (t >= t_green)
        sc = percep.scene

        ba = av.step(px, py, yaw, pts_base, race.state, now)
        use_ba = bool(race.state == 'ROADWORKS' and ba.get('active') and ba.get('plan_ok'))
        if use_ba and ba.get('pivot') and pivot_off:
            ba = {**ba, 'pivot': False, 'hold': True, 'v_des': 0.0, 'w_des': 0.0}
        ba_backup_active = bool(use_ba and ba.get('backup'))
        ba_pivot_active = bool(use_ba and ba.get('pivot'))
        ba_hold_active = bool(use_ba and ba.get('hold'))
        if ba_pivot_active:
            pivots_rw += dt
        if use_ba and not (ba_backup_active or ba_pivot_active or ba_hold_active) and ba['path_xy']:
            if ba['replace_path'] or race.path is None:
                try:
                    race.path = course.Path(ba['path_xy'])
                except ValueError:
                    pass

        if (race.path is not None and race.state not in ('TURN_IN', 'TURN_OUT', 'DONE')
                and (now - state_enter_t) > 0.8 and not (ba_backup_active or ba_pivot_active or ba_hold_active)):
            ct = core.polyline_min_dist(race.path.xy, px, py)
            ct_limit = cfg.max_cross_track_m
            if race.state == 'BUMPS_ZIGZAG':
                ct_limit = min(ct_limit, 0.14)
            elif race.state == 'ROADWORKS':
                ct_limit = min(ct_limit, 0.26)
            if race.state == 'ROADWORKS' and py < 1.05:
                ct_limit = max(ct_limit, 0.40)
            if ct > ct_limit:
                fail = f'ct_guard({ct:.2f})'
                break

        gate_ok = (sc.gate_open or gate_open_sim) and ((now - state_enter_t) >= cfg.gate_min_hold_s)
        scene_for_race = SimpleNamespace(
            green=(sc.green and t >= t_green), first=(sc.first or ba['first_side']),
            free=sc.free, gate_open=gate_ok,
            front_blocked=sc.front_blocked, rear_blocked=sc.rear_blocked)
        pose_r = (px - cfg.sprint_advance_m, py, yaw) if race.state == 'SPRINT' else (px, py, yaw)
        cmd_race = race.step(now, pose_r, (abs(v), abs(w)), scene_for_race)
        if race.state != last_state:
            last_state = race.state
            state_enter_t = now
            integ_v = 0.0
            v_des_cur = 0.0
            if race.state == 'TO_GATE' and race.path is not None:
                pts = [(float(x), float(y)) for x, y in race.path.xy]
                pts[-1] = (course.GATE_STOP[0] + cfg.gate_stop_shift_m, course.GATE_STOP[1])
                race.path = course.Path(pts)
        if race.state == 'DONE':
            done_t = getattr(race, '_done_t', None)
            if done_t is None:
                race._done_t = now
            elif now - race._done_t >= 1.2:
                break
        state_age = now - state_enter_t
        if race.state not in ('WAIT_GREEN', 'WAIT_GATE', 'DONE', 'TIMEOUT') and state_age > cfg.max_state_s:
            fail = f'state_timeout({race.state},{state_age:.1f}s)'
            break

        reason_guard = None
        if ba_backup_active:
            cmd_race = (float(ba['v_des']), float(ba['w_des']))
        elif ba_pivot_active:
            cmd_race = (0.0, float(ba['w_des']))
        elif ba_hold_active:
            cmd_race = (0.0, 0.0)
        if race.state in ('WAIT_GREEN', 'DONE'):
            cmd_out = STOP
            reason_guard = race.state.lower()
        elif (cmd_race[0] > 0 and sc.front_blocked) or (cmd_race[0] < 0 and sc.rear_blocked):
            cmd_out = STOP
            reason_guard = 'lidar_obstacle_guard'
            race.interrupt()
        else:
            cmd_out = cmd_race

        v_des = float(cmd_out[0])
        w_des = float(cmd_out[1])
        if race.state in ('BUMPS_ZIGZAG', 'ROADWORKS') and v_des > 0.0:
            turn = min(1.0, max(0.0, (abs(w_des) - 0.25) / 0.65))
            limited = min(v_des, 0.24 - 0.13 * turn)
            w_des *= limited / v_des
            v_des = limited
        if race.state == 'SPRINT' and reason_guard is None and v_des > 0.0 and race.path is not None:
            remaining = max(0.0, race.path.s[-1] - race.path.progress)
            v_allow = math.sqrt(max(0.0, 2.0 * cfg.sprint_brake_a * max(0.0, remaining - 0.009)))
            v_des = min(v_des, v_allow)
        if reason_guard is None and cmd_race[0] > 0.0 and 0.0 < v_des < cfg.v_creep_min:
            v_des = cfg.v_creep_min

        on_bend = race.state in ('BUMPS_ZIGZAG', 'ROADWORKS')
        w_chk = 0.60 * w_chk + 0.40 * w
        if on_bend and core.bend_fault(v, w_chk, v_des, w_des):
            fail = 'bend_fault'
            break
        v_meas_f = v if t < 0.15 else (0.60 * v_meas_f + 0.40 * v)

        if v_des == 0.0 or reason_guard is not None:
            v_cmd = 0.0
            v_des_cur = 0.0
            integ_v = 0.0
        else:
            delta = v_des - v_des_cur
            rate_lim = cfg.accel_ramp if abs(v_des) > abs(v_des_cur) else cfg.decel_ramp
            v_des_cur += max(-rate_lim * dt, min(rate_lim * dt, delta))
            forward_bend = on_bend and v_des > 0
            err_v = v_des_cur - (max(0.0, v_meas_f) if forward_bend else v_meas_f)
            u = cfg.k_vff * v_des_cur + cfg.kp_v * err_v + integ_v
            lim_hi = cfg.v_cmd_fwd_max if v_des > 0 else cfg.v_cmd_rev_max
            lim_lo = -cfg.v_cmd_rev_max if v_des < 0 else 0.0
            if on_bend and v_des > 0:
                lim_hi = min(lim_hi, 3.8 * v_des_cur + 0.08)
            v_cmd = max(lim_lo, min(lim_hi, u))
            if lim_lo < v_cmd < lim_hi and abs(err_v) < 0.12 and not (forward_bend and min(v, v_meas_f) < 0.0):
                integ_v = max(-cfg.integ_max, min(cfg.integ_max, integ_v + cfg.ki_v * err_v * dt))

        if reason_guard is not None or (v_des == 0.0 and race.state not in ('TURN_IN', 'TURN_OUT') and not ba_pivot_active):
            w_cmd = 0.0
        elif race.state == 'SPRINT' and reason_guard is None:
            y_err = py - course.START[1]
            w_cmd = max(-cfg.sprint_w_max, min(cfg.sprint_w_max,
                                              -(cfg.sprint_k_y * y_err + cfg.sprint_k_psi * yaw) - cfg.sprint_k_wd * w))
        else:
            w_cmd = cfg.w_ff * w_des + cfg.w_fb * (w_des - w)
            w_lim = cfg.w_max_turn if race.state in ('TURN_IN', 'TURN_OUT') else (cfg.w_max_reverse if v_des < 0 else cfg.w_max_drive)
            w_cmd = max(-w_lim, min(w_lim, w_cmd))
            if race.state in ('TURN_IN', 'TURN_OUT') and abs(w_des) > 1e-3 and abs(w_cmd) < cfg.w_turn_min_cmd:
                w_cmd = math.copysign(cfg.w_turn_min_cmd, w_des)
            if v_des == 0.0 and race.state not in ('TURN_IN', 'TURN_OUT'):
                w_cmd = 0.0 if abs(w_des) < 0.05 else max(-0.3, min(0.3, w_cmd))

        max_step_v = cfg.v_cmd_slew_rate * dt
        v_cmd = v_cmd_prev + max(-max_step_v, min(max_step_v, v_cmd - v_cmd_prev))
        v_cmd_prev = v_cmd
        v_target = 0.42 * v_cmd
        tau_v = 0.45 if abs(v_target) > abs(v) and v_target * v >= 0 else 0.25
        v += (v_target - v) / tau_v * dt
        tau_w = 0.31 if abs(w_cmd) > 1e-3 else 0.15
        w += (0.82 * w_cmd - w) / tau_w * dt
        px += v * math.cos(yaw) * dt
        py += v * math.sin(yaw) * dt
        yaw = (yaw + w * dt + math.pi) % (2 * math.pi) - math.pi

        fx_nose = px + 0.066 * math.cos(yaw)
        waiting_g = (-0.625 <= fx_nose <= -0.24 and abs(py + 0.88) < 0.18
                     and math.cos(yaw) < -0.9 and abs(v) < 0.008 and abs(w) < 0.025)
        if not waiting_g:
            gate_hold_start = None
        elif gate_hold_start is None:
            gate_hold_start = t
        elif not gate_open_sim and t - gate_hold_start >= 3.5:
            gate_open_sim = True

        t_next = t + dt
        rec['x'].append(px)
        rec['y'].append(py)
        rec['yaw'].append(yaw)
        rec['v'].append(v)
        rec['w'].append(w)
        rec['cmd_v'].append(v_des if reason_guard is None else 0.0)
        rec['cmd_w'].append(w_des if reason_guard is None and (v_des != 0.0 or ba_pivot_active) else 0.0)
        rec['light'].append(light)
        rec['gate'].append('open' if gate_open_sim else 'closed')
        t = t_next

    tr = Trace.__new__(Trace)
    tr.draw = {'first': first, 'occupied': occupied}
    for k in ('x', 'y', 'yaw', 'v', 'w', 'cmd_v', 'cmd_w'):
        setattr(tr, k, np.array(rec[k], dtype=float))
    tr.t = np.arange(1, len(rec['x']) + 1) * dt
    tr.light = np.array(rec['light'])
    tr.open = np.array([g == 'open' for g in rec['gate']])
    tr.c, tr.s = np.cos(tr.yaw), np.sin(tr.yaw)
    tr.still = (np.abs(tr.v) < .009) & (np.abs(tr.w) < .03) & (np.abs(tr.cmd_v) < .001) & (np.abs(tr.cmd_w) < .001)
    js = judge_score(tr)
    return {
        'score': js['score'], 'verified': js['verified'], 'lap_s': js['lap_s'],
        'wheel_margin_m': js['wheel_margin_m'], 'issues': js['issues'],
        'states': seen_states, 'pivot_s': round(pivots_rw, 2),
        'fail': fail, 'end_state': race.state,
    }
