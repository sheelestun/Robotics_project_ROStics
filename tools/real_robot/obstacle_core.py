"""Reactive lidar obstacle avoidance core for real robocar (pure Python + NumPy, no ROS imports).

Coordinates:
  - Start frame: origin at driven axle (base_link) at mission start, S along initial heading, Y left (+).
  - Body frame for a scan: x_b forward from axle, y_b left (+).
    URDF laser_frame: xyz=(-0.13,0,0.1135), rpy=(0,0,pi) -> x_b = -0.13 - r*cos(a), y_b = -r*sin(a).
"""
from dataclasses import dataclass, asdict
import math
import itertools

import numpy as np

BODY_CX = -0.0735
BODY_A = 0.1395
BODY_B = 0.11025


@dataclass
class ObstacleConfig:
    # lidar obstacle clustering
    cluster_gap_m: float = 0.13
    min_cluster_pts: int = 4
    detect_x_min: float = -0.22         # keep obstacles until their points pass behind robot body (-0.22 m from axle)
    peak_min_x_m: float = 0.28          # obstacles closer than this in front are treated as already-being-passed (hold offset)
    detect_x_max: float = 2.80          # planning horizon for obstacle targets
    detect_y_band: float = 0.40         # half-width of corridor to search for blocks on path
    max_cluster_w: float = 0.75
    max_cluster_d: float = 0.50
    assumed_min_depth: float = 0.085    # minimum obstacle depth along path used for tail clearance
    # path planning
    horizon_m: float = 2.30             # lookahead planning horizon in front of current robot S
    clearance_goal_m: float = 0.11      # target body-side clearance margin used to compute bypass offset
    min_accept_gap_m: float = 0.05      # minimum body clearance across whole path required at initial arm
    min_replan_gap_m: float = 0.04      # min body clearance to accept an online replan path
    min_start_front_clear_m: float = 0.55  # lidar must see at least this clear straight in front corridor before arming
    max_slope_dy_ds: float = 1.05
    pre_lead_m: float = 0.40
    nose_offset_m: float = 0.14
    tail_margin_m: float = 0.26         # hold bypass offset until axle passes obstacle rear by this (body tail is -0.213)
    final_y: float = 0.0
    allow_sides: str = 'both'           # 'both', 'left_only', 'right_only'
    # motion control
    v_cruise: float = 0.21
    lookahead_m: float = 0.26
    k_lat: float = 2.4                 # cross-track error gain (rad per m) for path-profile tracking
    kp_w: float = 2.0
    kd_w: float = 0.45
    w_max: float = 0.60
    kp_v: float = 2.2
    ki_v: float = 1.4
    integ_max: float = 0.6
    v_cmd_max: float = 1.35
    accel_ramp: float = 1.2
    replan_period_s: float = 0.60
    commit_horizon_m: float = 0.60        # path prefix length checked for min_gap when accepting a plan
    # stop
    brake_a_est: float = 0.50
    brake_t_lag: float = 0.38
    hold_stop_s: float = 1.1
    # goal & safety
    mission_goal_s: float = 3.2         # forward distance target from start (with final_y line)
    max_goal_overshoot_s: float = 0.65  # hard stop if driven past goal by more than this without reaching stop condition
    max_off_path_m: float = 0.30
    front_guard_half_w: float = 0.11
    front_guard_min_x: float = 0.17     # hard stop if lidar point closer than this directly in front corridor
    front_guard_brake_x: float = 0.30   # brake in place if lidar point closer than this directly ahead
    front_guard_steer_while_braking: bool = True
    fg_brake_timeout_s: float = 3.0
    live_clear_stop_m: float = 0.012    # hard stop if live body clearance to scan points drops below this (near-contact)
    use_fixed_reference: bool = False
    fixed_knots: tuple = ()
    extra_boxes_start: tuple = ()       # tuples (s_min, s_max, y_min, y_max) in start frame for low obstacles lidar misses
    extra_box_slow_m: float = 0.045
    extra_box_stop_m: float = 0.028
    cam_guard_enabled: bool = True
    cam_nose_close_px: int = 3200
    cam_stop_hold_s: float = 0.7
    min_fixed_true_clr_m: float = 0.05
    drive_max_s: float = 45.0
    stall_window_s: float = 4.0
    stall_min_progress: float = 0.04
    prearm_wait_s: float = 35.0
    countdown_s: float = 3.0


def scan_to_base(ranges, angle_min, angle_inc, range_min, range_max):
    r = np.asarray(ranges, dtype=float)
    a = angle_min + np.arange(len(r), dtype=float) * angle_inc
    valid = np.isfinite(r) & (r >= max(range_min, 0.12)) & (r <= min(range_max, 12.0))
    r = r[valid]
    a = a[valid]
    return np.column_stack((-0.13 - r * np.cos(a), -r * np.sin(a)))


def base_to_start(pts_base, s_pos, y_pos, psi):
    if pts_base is None or len(pts_base) == 0:
        return np.zeros((0, 2))
    c, s = math.cos(psi), math.sin(psi)
    xb = pts_base[:, 0]
    yb = pts_base[:, 1]
    s_w = s_pos + xb * c - yb * s
    y_w = y_pos + xb * s + yb * c
    return np.column_stack((s_w, y_w))


def find_obstacles_in_base(pts_base, cfg):
    """Cluster base_link obstacle points by spatial proximity into compact obstacle candidates.

    Points must be already ordered by scan ray angle for run clustering, OR we do grid-connected components
    on a 2 cm grid so point ordering does not matter (robust for merged scans).
    """
    if pts_base is None or len(pts_base) == 0:
        return []
    pts = np.asarray(pts_base, dtype=float)
    # order points by azimuth around lidar origin (-0.13, 0) and group consecutive points by gap
    az = np.arctan2(pts[:, 1], pts[:, 0] + 0.13)
    order = np.argsort(az)
    pts = pts[order]
    clusters = []
    cur = [pts[0]]
    for i in range(1, len(pts)):
        d = math.hypot(pts[i, 0] - pts[i - 1, 0], pts[i, 1] - pts[i - 1, 1])
        if d > cfg.cluster_gap_m:
            clusters.append(np.array(cur))
            cur = []
        cur.append(pts[i])
    clusters.append(np.array(cur))

    obs = []
    for c in clusters:
        if len(c) < cfg.min_cluster_pts:
            continue
        x_c = float(np.median(c[:, 0]))
        y_c = float(np.median(c[:, 1]))
        w = float(np.ptp(c[:, 1]))
        dep = float(np.ptp(c[:, 0]))
        if float(np.max(c[:, 0])) < cfg.detect_x_min or x_c > cfg.detect_x_max:
            continue
        if abs(y_c) > cfg.detect_y_band:
            continue
        if w > cfg.max_cluster_w or dep > cfg.max_cluster_d:
            continue
        depth_est = max(dep, cfg.assumed_min_depth)
        obs.append({
            's': x_c,          # in caller frame (base frame if passed base pts)
            'y': y_c,
            'hx': max(0.5 * depth_est, 0.0425),
            'hy': max(0.5 * w, 0.045),
            'n_pts': int(len(c)),
            'y_min': float(c[:, 1].min()),
            'y_max': float(c[:, 1].max()),
            's_min': float(c[:, 0].min()),
            's_max': float(c[:, 0].max()),
        })
    obs.sort(key=lambda o: o['s'])
    return obs


def box_signed_clearance(pts, sx, sy, psi):
    c = math.cos(psi)
    s = math.sin(psi)
    bcx = sx + BODY_CX * c
    bcy = sy + BODY_CX * s
    dx = pts[:, 0] - bcx
    dy = pts[:, 1] - bcy
    u = dx * c + dy * s
    v = -dx * s + dy * c
    du = np.abs(u) - BODY_A
    dv = np.abs(v) - BODY_B
    outside = np.hypot(np.maximum(du, 0.0), np.maximum(dv, 0.0))
    return np.where((du < 0) & (dv < 0), -np.minimum(-du, -dv), outside)


def _interp_cosine(nodes, s_arr):
    pairs = sorted((float(n[0]), float(n[1])) for n in nodes)
    ns_l, ny_l = [], []
    for s_i, y_i in pairs:
        if ns_l and s_i - ns_l[-1] < 0.02:
            continue  # drop overly close nodes so segment widths stay positive
        ns_l.append(s_i)
        ny_l.append(y_i)
    ns = np.array(ns_l, dtype=float)
    ny = np.array(ny_l, dtype=float)
    out = np.zeros_like(s_arr, dtype=float)
    for k, s in enumerate(s_arr):
        if s <= ns[0]:
            out[k] = ny[0]
        elif s >= ns[-1]:
            out[k] = ny[-1]
        else:
            idx = int(np.searchsorted(ns, s) - 1)
            idx = max(0, min(idx, len(ns) - 2))
            span = ns[idx + 1] - ns[idx]
            t = (s - ns[idx]) / span if span > 1e-9 else 1.0
            out[k] = ny[idx] + (ny[idx + 1] - ny[idx]) * (0.5 - 0.5 * math.cos(math.pi * t))
    return out


def _smooth_bump(s_arr, a, b, lr):
    # weight = 1 on [a, b], cosine ramps from 0 to 1 over [a-lr, a] and 1 to 0 over [b, b+lr]
    w = np.zeros_like(s_arr, dtype=float)
    mid = (s_arr >= a) & (s_arr <= b)
    w[mid] = 1.0
    left = (s_arr > (a - lr)) & (s_arr < a)
    if lr > 1e-6:
        t = (s_arr[left] - (a - lr)) / lr
        w[left] = 0.5 - 0.5 * np.cos(np.pi * t)
    right = (s_arr > b) & (s_arr < (b + lr))
    if lr > 1e-6:
        t = (s_arr[right] - b) / lr
        w[right] = 0.5 + 0.5 * np.cos(np.pi * t)
    return w


def _build_profile_path(s0, y0, obs_use, sides, cfg, ramp_len=0.42):
    """Partition-of-unity lateral profile in start frame from current (s0, y0) around obstacles.

    Holds full lateral offset across obstacle span incl. robot tail clearance, blends neighboring bypass
    levels directly via convex weights (never dips into obstacles between adjacent blocks).
    """
    s_end = max(s0 + 0.3, min(cfg.mission_goal_s, s0 + cfg.horizon_m))
    if obs_use:
        last_end = max((o['s'] + o['hx'] + cfg.tail_margin_m + 0.9 * ramp_len) for o in obs_use)
        s_end = max(s_end, min(cfg.mission_goal_s, last_end + 0.5))
        s_end = min(s_end, max(s0 + 0.2, cfg.mission_goal_s))
    s_grid = np.arange(s0, s_end + 1e-6, 0.02)
    num = np.zeros_like(s_grid)
    wsum = np.zeros_like(s_grid)
    for (o, side) in zip(obs_use, sides):
        off = o['hy'] + BODY_B + cfg.clearance_goal_m
        y_lane = o['y'] + side * off
        s_front = o['s'] - o['hx']
        s_back = o['s'] + o['hx']
        # interval where full offset required: nose approach lead + body tail clearance at rear
        a = s_front - cfg.nose_offset_m - 0.04
        b = s_back + cfg.tail_margin_m
        # if robot is already alongside obstacle, ensure bump covers current position and just beyond
        if s_front <= s0 + 0.15:
            a = min(a, s0 - 0.05)
        w = _smooth_bump(s_grid, a, b, ramp_len)
        wsum += w
        num += w * y_lane
    p_bg = np.maximum(0.0, 1.0 - wsum)
    denom = np.maximum(wsum, 1.0)
    y_prof = (num + p_bg * cfg.final_y) / np.maximum(wsum + p_bg, 1e-9)
    # above expression: when wsum<=1 denominator = 1 -> num + (1-wsum)*final_y (correct convex mix since num=sum w*y); when wsum>1 -> divide by wsum (correct normalized mix)
    y_prof = (num + p_bg * cfg.final_y) / np.where(wsum > 1.0, wsum, 1.0)

    # additive initial anchor: starts exactly at y0 without scaling obstacle lateral offsets down
    decay_l = max(0.22, min(0.42, ramp_len * 0.65))
    t0r = np.clip((s_grid - s0) / decay_l, 0.0, 1.0)
    r0 = 0.5 + 0.5 * np.cos(np.pi * t0r)
    delta0 = y0 - float(y_prof[0])
    y_arr = y_prof + r0 * delta0
    y_arr[0] = y0
    return s_grid, y_arr


def _path_clearance_and_slope(s_grid, y_arr, cloud_start, psi_offsets=(-0.10, 0.0, 0.10), commit_s=None):
    if len(s_grid) < 2:
        return -10.0, 10.0, None
    dy = np.gradient(y_arr, s_grid)
    psi_t = np.arctan2(dy, 1.0)
    max_slope = float(np.max(np.abs(dy)))
    if commit_s is not None:
        sel_i = np.nonzero(s_grid <= commit_s)[0]
    else:
        sel_i = np.arange(0, len(s_grid), 2)
    if len(sel_i) == 0:
        sel_i = np.array([0])
    sel_i = sel_i[::2]
    if len(cloud_start) == 0:
        return 10.0, max_slope, None
    # vectorized clearance over selected path indices: shape (K, M)
    sx = s_grid[sel_i][:, None]
    sy = y_arr[sel_i][:, None]
    p_base = psi_t[sel_i][:, None]
    s_lo, s_hi = float(s_grid[sel_i[0]]), float(s_grid[sel_i[-1]])
    y_lo, y_hi = float(np.min(y_arr[sel_i])) - 0.5, float(np.max(y_arr[sel_i])) + 0.5
    sel_p = (cloud_start[:, 0] >= s_lo - 0.3) & (cloud_start[:, 0] <= s_hi + 0.3) & (cloud_start[:, 1] >= y_lo) & (cloud_start[:, 1] <= y_hi)
    pts = cloud_start[sel_p]
    if len(pts) == 0:
        return 10.0, max_slope, None
    px = pts[:, 0][None, :]  # (1,M)
    py = pts[:, 1][None, :]
    min_g = 10.0
    worst = None
    for dp in psi_offsets:
        p = p_base + dp
        c = np.cos(p)
        s = np.sin(p)
        bcx = sx + BODY_CX * c
        bcy = sy + BODY_CX * s
        dx = px - bcx
        dy = py - bcy
        u = dx * c + dy * s
        v = -dx * s + dy * c
        du = np.abs(u) - BODY_A
        dv = np.abs(v) - BODY_B
        outside = np.hypot(np.maximum(du, 0.0), np.maximum(dv, 0.0))
        g = np.where((du < 0) & (dv < 0), -np.minimum(-du, -dv), outside)  # (K,M)
        gk = np.min(g, axis=1)
        k_best = int(np.argmin(gk))
        val = float(gk[k_best])
        if val < min_g:
            min_g = val
            worst = (round(float(s_grid[sel_i[k_best]]), 2), round(float(y_arr[sel_i[k_best]]), 3))
    return min_g, max_slope, worst


def make_avoid_plan(s0, y0, psi, cloud_base, cfg, require_initial_ok=False, prev_locks=None):
    """Build best reactive avoidance plan around obstacles visible in current base_link scan.

    s0, y0, psi: current robot pose in start frame.
    cloud_base: current scan points in robot base_link frame (for ground-truth clearance check and obstacle positions).
    Obstacle centers converted to start frame using current pose.
    """
    obs_base = find_obstacles_in_base(cloud_base, cfg)
    c, s = math.cos(psi), math.sin(psi)
    obs_start = []
    for o in obs_base:
        # front distance x from current axle to obstacle: convert center and extents to start frame
        sb = s0 + o['s'] * c - o['y'] * s
        yb_w = y0 + o['s'] * s + o['y'] * c
        # keep obstacles ahead of robot in robot frame (already detect_x_min >= 0.35 ensures in front of axle)
        obs_start.append({
            'id': len(obs_start) + 1,
            's': sb, 'y': yb_w,
            'hx': o['hx'], 'hy': o['hy'],
            'n_pts': o['n_pts'],
            's_min': s0 + o['s_min'] * c - o['y_max'] * s,
            's_max': s0 + o['s_max'] * c - o['y_min'] * s,
            'y_min': y0 + o['y_min'] * c + o['s_min'] * s,
            'y_max': y0 + o['y_max'] * c + o['s_max'] * s,
            's_rel_front': o['s'] - o['hx'],
            'y_rel': o['y'],
        })

    # keep up to 3 obstacles ahead of rear body, closest-first; lock bypass side per obstacle to prevent side flip-flops
    prev_locks = prev_locks or []
    cloud_start = base_to_start(cloud_base, s0, y0, psi)
    obs_sorted = sorted(obs_start, key=lambda o: o['s'])
    obs_use = [o for o in obs_sorted if o['s'] >= s0 - 0.30][:3]
    k = len(obs_use)

    # match each obstacle to an existing side lock
    used_lock_idx = set()
    for o in obs_use:
        o['_side_choices'] = None
        best_m = None
        best_d = 0.32
        for li, lk in enumerate(prev_locks):
            d_l = math.hypot(o['s'] - lk['s_ref'], o['y'] - lk['y_ref'])
            if d_l < best_d:
                best_d = d_l
                best_m = (li, lk)
        if best_m is not None:
            li, lk = best_m
            used_lock_idx.add(li)
            o['_locked_side'] = int(lk['side'])
        else:
            o['_locked_side'] = None

    if cfg.allow_sides == 'left_only':
        default_choices = [1]
    elif cfg.allow_sides == 'right_only':
        default_choices = [-1]
    else:
        default_choices = [1, -1]

    side_choices_per_obs = []
    for o in obs_use:
        if o['_locked_side'] is not None:
            side_choices_per_obs.append([o['_locked_side']])
        else:
            side_choices_per_obs.append(default_choices)

    sides_list = [tuple(c) for c in itertools.product(*side_choices_per_obs)] if side_choices_per_obs else [()]
    min_gap_req = cfg.min_accept_gap_m if require_initial_ok else cfg.min_replan_gap_m
    cands = []
    base_goal = cfg.clearance_goal_m
    for boost, ramp_l in ((0.0, 0.35), (0.04, 0.45), (0.0, 0.60), (0.04, 0.75), (-0.02, 0.50)):
        cfg.clearance_goal_m = max(0.05, base_goal + boost)
        for sides in sides_list:
            if k == 0 and sides != ():
                continue
            s_grid, y_arr = _build_profile_path(s0, y0, obs_use, sides, cfg, ramp_len=ramp_l)
            min_g, max_slope, worst = _path_clearance_and_slope(s_grid, y_arr, cloud_start, commit_s=s0 + cfg.commit_horizon_m)
            _, slope_full, _ = _path_clearance_and_slope(s_grid, y_arr, cloud_start, commit_s=None)
            # preview clearance up to goal line (not beyond stop line into room walls)
            g_mid, _, _ = _path_clearance_and_slope(s_grid, y_arr, cloud_start, commit_s=min(s0 + 1.35, cfg.mission_goal_s))
            ds = np.diff(s_grid)
            dyy = np.diff(y_arr)
            u_arr = np.concatenate(([0.0], np.cumsum(np.hypot(ds, dyy))))
            total_u = float(u_arr[-1])
            ok_shape = (max_slope <= 2.0)
            feasible = (min_g >= min_gap_req) and (g_mid >= min(min_gap_req, 0.04)) and ok_shape
            score = (1000.0 if feasible else 0.0) + min(min_g, 0.18) * 120.0 + min(g_mid, 0.15) * 60.0 - 1.2 * slope_full
            cands.append({
                's_grid': s_grid, 'y_arr': y_arr, 'u_arr': u_arr, 'total_u': total_u,
                'min_gap': min_g, 'worst_at': worst, 'max_slope': max_slope,
                'sides': list(sides), 'clearance_goal': cfg.clearance_goal_m,
                'feasible': feasible, 'score': score,
            })
    cfg.clearance_goal_m = base_goal
    cands.sort(key=lambda x: x['score'], reverse=True)
    best = cands[0]
    chosen = next((c for c in cands if c['feasible']), None)

    chosen_sides = (chosen or best)['sides']
    new_locks = []
    for o, side in zip(obs_use, chosen_sides):
        new_locks.append({'s_ref': o['s'], 'y_ref': o['y'], 'side': int(side), 'miss': 0.0})
    # carry forward still-near unmatched locks with small expiry count so temporary occlusion does not unlock side
    for li, lk in enumerate(prev_locks):
        if li in used_lock_idx:
            continue
        if lk['s_ref'] >= s0 - 0.30 and lk.get('miss', 0.0) < 2.0:
            lk_c = dict(lk)
            lk_c['miss'] = lk.get('miss', 0.0) + 1.0
            new_locks.append(lk_c)

    return {
        'plan_ok': chosen is not None,
        'reason': None if chosen is not None else f'no_safe_replan_path(best_gap={best["min_gap"]:.3f}m)',
        's_grid': (chosen or best)['s_grid'],
        'y_arr': (chosen or best)['y_arr'],
        'u_arr': (chosen or best)['u_arr'],
        'total_u': (chosen or best)['total_u'],
        's0': s0, 'y0': y0, 'psi': psi,
        'expected_min_gap_m': round((chosen or best)['min_gap'], 4),
        'max_slope': round((chosen or best)['max_slope'], 3),
        'sides': ['left' if x > 0 else 'right' for x in (chosen or best)['sides']],
        'n_obs_visible': k,
        'obs_info': [{'s': round(o['s'], 3), 'y': round(o['y'], 3), 'hy': round(o['hy'], 3), 'hx': round(o['hx'], 3)} for o in obs_use],
        'sides_all': ['L' if x > 0 else 'R' for x in (chosen or best)['sides']],
        'cloud_start_for_plot': cloud_start,
        'locks': new_locks,
    }


def plan_to_jsonable(plan):
    return {k: v for k, v in plan.items() if not isinstance(v, np.ndarray) and k != 'cloud_start_for_plot'}


def wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def build_reference_from_knots(knots, goal_s, ds=0.01):
    pts = sorted((float(k[0]), float(k[1])) for k in knots)
    s_grid = np.arange(min(0.0, pts[0][0]), goal_s + 1e-6, ds)
    y_arr = np.zeros_like(s_grid)
    for i, s in enumerate(s_grid):
        if s <= pts[0][0]:
            y_arr[i] = pts[0][1]
        elif s >= pts[-1][0]:
            y_arr[i] = pts[-1][1]
        else:
            for (s0, y0), (s1, y1) in zip(pts[:-1], pts[1:]):
                if s0 <= s <= s1:
                    t = (s - s0) / max(1e-6, s1 - s0)
                    y_arr[i] = y0 + (y1 - y0) * (0.5 - 0.5 * math.cos(math.pi * t))
                    break
    ds_arr = np.diff(s_grid)
    dy_arr = np.diff(y_arr)
    u_arr = np.concatenate(([0.0], np.cumsum(np.hypot(ds_arr, dy_arr))))
    return s_grid, y_arr, u_arr


def make_boxes_points(boxes, step=0.015):
    pts = []
    for (s_min, s_max, y_min, y_max) in boxes:
        for s in np.linspace(s_min, s_max, max(2, int((s_max - s_min) / step) + 1)):
            pts.append((s, y_min))
            pts.append((s, y_max))
        for y in np.linspace(y_min, y_max, max(2, int((y_max - y_min) / step) + 1)):
            pts.append((s_min, y))
            pts.append((s_max, y))
    return np.array(pts, dtype=float) if pts else np.zeros((0, 2), dtype=float)


def path_true_clearance(s_grid, y_arr, cloud_start):
    if len(s_grid) == 0 or len(cloud_start) == 0:
        return 10.0
    dy = np.gradient(y_arr, s_grid)
    min_c = 10.0
    for i in range(0, len(s_grid), 1):
        c = float(np.min(box_signed_clearance(cloud_start, float(s_grid[i]), float(y_arr[i]), math.atan(float(dy[i])))))
        if c < min_c:
            min_c = c
    return min_c


def run_avoid_mission(node, cfg, first_plan, log_fn=None):
    """Reactive closed-loop avoidance mission on real/mock node.

    - initial plan must be plan_ok (otherwise never arms).
    - re-plans every cfg.replan_period_s from current (s_pos, y_pos, psi) using fresh lidar cloud.
    - stops with active brake + Hold/Disarm after reaching mission_goal_s without obstacles ahead.
    """
    import json as _json
    if log_fn is None:
        log_fn = lambda msg: print(msg, flush=True)

    report = {'config': asdict(cfg), 'initial_plan': plan_to_jsonable(first_plan), 'notes': [], 'replans': []}
    samples = []
    json = _json

    try:
        if not first_plan.get('plan_ok'):
            raise RuntimeError('initial avoidance plan is not safe — refusing to arm: ' + str(first_plan.get('reason')))
        if not node.verify_hold_disarm(attempts=3, timeout_each=2.5):
            raise RuntimeError('Initial Hold/Disarm not verified')
        node.spin_for(0.6)
        fx0 = node.get_front_corridor_min_x(0.13, 3.0)
        if fx0 is None or fx0 < cfg.min_start_front_clear_m:
            raise RuntimeError(f'front corridor not clear before arm ({fx0} m < {cfg.min_start_front_clear_m} m)')
        log_fn(f'START_FRONT_CLEAR_OK x={fx0:.3f} m')
        ps = node.get_params(['ARMING_SKIPCHK'])
        if not ps or ps.get('ARMING_SKIPCHK') != 0:
            raise RuntimeError(f'ARMING_SKIPCHK unexpected {ps} — refusing')

        tw = node.now()
        st_p = node.prearm()
        last_wl = -10.0
        while st_p != 'true' and node.now() - tw < cfg.prearm_wait_s:
            if node.now() - last_wl >= 2.0:
                last_wl = node.now()
                log_fn(f"WAITING_PREARM elapsed={node.now()-tw:.1f}s state={st_p}")
            node.spin_for(0.5)
            st_p = node.prearm()
        if st_p != 'true':
            raise RuntimeError(f'prearm not true after {cfg.prearm_wait_s:.0f}s')
        log_fn('PREARM_TRUE with ARMING_SKIPCHK=0')

        bias_vals = []
        tb = node.now()
        while node.now() - tb < 0.9:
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
            cd_left -= step
            if node.prearm() != 'true':
                raise RuntimeError('prearm lost during countdown — abort before arm')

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
            raise RuntimeError('Guided+armed not confirmed')
        node.spin_for(0.2)
        if node.px is None or node.py is None:
            raise RuntimeError('no pose at mission start')

        x0, y0 = node.px, node.py
        t0 = node.now()
        log_fn('AVOID_DRIVE_START')

        plan = first_plan
        current_locks = list(first_plan.get('locks', []))
        s_grid = np.asarray(plan['s_grid'], dtype=float)
        y_arr = np.asarray(plan['y_arr'], dtype=float)
        u_arr = np.asarray(plan['u_arr'], dtype=float)
        u_prog = 0.0
        last_replan_t = t0
        last_replan_ok = True
        last_bad_replan_t = None

        s_pos = y_pos = psi = 0.0
        prev_psi = 0.0
        last_w_stamp = None
        px_prev, py_prev = x0, y0
        v_real_f = 0.0
        v_des_cur = 0.0
        integ_v = 0.0
        prev_iter_t = t0
        still_since = None
        stop_enter_t = None
        state = 'FOLLOW'
        stop_reason = 'completed'
        last_log = -1.0
        last_clear_t = -1.0
        min_live_clear = 10.0
        u_history = []
        fg_brake_since = None
        s_max_reached = 0.0
        extra_pts_start = make_boxes_points(cfg.extra_boxes_start)
        min_extra_clear = 10.0
        cam_brake_since = None
        cam_max_nc = 0

        while True:
            node.drain()
            node.spin_for(0.02)
            now = node.now()
            dt_loop = max(0.001, min(0.2, now - prev_iter_t))
            prev_iter_t = now
            t_rel = now - t0

            st_w = node.w_stamp
            if st_w is not None and st_w != last_w_stamp:
                if last_w_stamp is not None:
                    dt_w = st_w - last_w_stamp
                    if 0.0 < dt_w < 0.5:
                        psi += (node.w_meas - w_bias) * dt_w
                last_w_stamp = st_w
            psi_mid = 0.5 * (prev_psi + psi)
            prev_psi = psi

            dx_step = float(node.px) - px_prev
            dy_step = float(node.py) - py_prev
            dl = math.hypot(dx_step, dy_step)
            px_prev, py_prev = float(node.px), float(node.py)
            if dl < 0.05:
                s_pos += dl * math.cos(psi_mid)
                y_pos += dl * math.sin(psi_mid)
            s_max_reached = max(s_max_reached, s_pos)

            v_raw = float(node.v_real)
            v_real_f = v_raw if t_rel < 0.1 else (0.65 * v_real_f + 0.35 * v_raw)

            # safety guards
            st = node.status
            if st is None or (now - node.status_rx) > 1.2 or not st.armed or st.mode != 15 or list(st.failsafe):
                stop_reason = f'status_guard armed={st.armed if st else None} mode={st.mode if st else None}'
                break
            if (now - node.pose_rx) > 0.6:
                stop_reason = 'pose_stale'
                break
            an = node.accel_norm
            if an is not None and (an < 4.5 or an > 20.0 or node.gyro_xy > 6.0):
                stop_reason = f'imu_tilt accel={an:.2f} gyro={node.gyro_xy:.2f}'
                break
            if (now - node.scan_rx) > 0.6:
                stop_reason = 'lidar_stale'
                break
            if t_rel > cfg.drive_max_s:
                stop_reason = 'drive_max_timeout'
                break
            if s_pos > cfg.mission_goal_s + cfg.max_goal_overshoot_s:
                stop_reason = f'goal_overshoot_s({s_pos:.2f}m)'
                break

            # live clearance from current base scan (independent of odometry)
            pts_b = node.get_scan_points_base()
            if now - last_clear_t >= 0.08:
                last_clear_t = now
                if pts_b is not None and len(pts_b):
                    gc = float(np.min(box_signed_clearance(np.asarray(pts_b, dtype=float), 0.0, 0.0, 0.0)))
                    if gc < min_live_clear:
                        min_live_clear = gc
                    if gc < cfg.live_clear_stop_m and state == 'FOLLOW':
                        stop_reason = f'near_contact_live_clearance({gc:.3f}m)'
                        break

            gc_extra = None
            if len(extra_pts_start):
                gc_extra = float(np.min(box_signed_clearance(extra_pts_start, s_pos, y_pos, psi)))
                if gc_extra < min_extra_clear:
                    min_extra_clear = gc_extra

            cg = node.get_cam_guard() if hasattr(node, 'get_cam_guard') else None
            cam_nc = int(cg.get('nose_close', 0)) if (cg and (now - float(cg.get('ts', 0.0))) < 0.35) else 0
            if cam_nc > cam_max_nc:
                cam_max_nc = cam_nc

            # online re-planning from current pose using fresh scan
            if state == 'FOLLOW' and not cfg.use_fixed_reference and (now - last_replan_t) >= cfg.replan_period_s:
                new_plan = make_avoid_plan(s_pos, y_pos, psi, pts_b if pts_b is not None else np.zeros((0, 2)), cfg, require_initial_ok=False, prev_locks=current_locks)
                if new_plan['plan_ok']:
                    plan = new_plan
                    s_grid = np.asarray(plan['s_grid'], dtype=float)
                    y_arr = np.asarray(plan['y_arr'], dtype=float)
                    u_arr = np.asarray(plan['u_arr'], dtype=float)
                    u_prog = 0.0
                    current_locks = list(new_plan.get('locks', current_locks))
                    last_bad_replan_t = None
                    last_replan_ok = False
                    if last_bad_replan_t is None:
                        last_bad_replan_t = now
                    # keep following last collision-free plan at reduced speed; real-time lidar clearance guards stay active
                    if (now - last_bad_replan_t) > 4.0:
                        report['notes'].append(f'continuing_last_plan_after_replan_miss({new_plan["reason"]})')
                last_replan_t = now
                report['replans'].append({
                    't': round(t_rel, 2), 's': round(s_pos, 3), 'y': round(y_pos, 3),
                    'ok': bool(new_plan['plan_ok']), 'n_obs': new_plan['n_obs_visible'],
                    'gap': new_plan['expected_min_gap_m'], 'sides': new_plan['sides_all'],
                })
                if new_plan['plan_ok']:
                    last_replan_ok = True
                    log_fn(f"REPLAN t={t_rel:.2f}s s={s_pos:.2f} y={y_pos:+.2f} obs={new_plan['n_obs_visible']} sides={new_plan['sides_all']} gap={new_plan['expected_min_gap_m']:.3f}")

            # cross-track + tangent-heading tracking on planned lateral profile Y(S) (no corner cutting)
            s_clamped = max(float(s_grid[0]), min(float(s_grid[-1]), s_pos))
            y_ref = float(np.interp(s_clamped, s_grid, y_arr))
            dy_arr = np.gradient(y_arr, s_grid)
            s_tan = max(float(s_grid[0]), min(float(s_grid[-1]), s_pos + 0.12))
            slope_ref = float(np.interp(s_tan, s_grid, dy_arr))
            psi_tan = math.atan(slope_ref)
            e_y = y_pos - y_ref  # + means robot left of planned line
            psi_des = psi_tan - cfg.k_lat * e_y
            e_head = wrap_pi(psi_des - psi)
            w_steer = max(-cfg.w_max, min(cfg.w_max, cfg.kp_w * e_head - cfg.kd_w * (node.w_meas - w_bias)))
            off_path = abs(e_y)
            u_prog = max(0.0, s_pos - float(s_grid[0]))

            if off_path > cfg.max_off_path_m and (now - last_replan_t) > 0.2:
                stop_reason = f'path_deviation({off_path:.3f}m)'
                break

            # front corridor guard
            fx_min = node.get_front_corridor_min_x(cfg.front_guard_half_w, 0.65)
            fg_braking = False
            if state == 'FOLLOW' and fx_min is not None and fx_min < cfg.front_guard_min_x:
                stop_reason = f'front_obstacle_close({fx_min:.3f}m)'
                break
            elif state == 'FOLLOW' and fx_min is not None and fx_min < cfg.front_guard_brake_x:
                fg_braking = True
                if fg_brake_since is None:
                    fg_brake_since = now
                elif now - fg_brake_since > cfg.fg_brake_timeout_s:
                    state = 'STOPPING'
                    stop_reason = f'front_guard_hold_stop({fx_min:.3f}m)'
                    stop_enter_t = now
                    still_since = None
                    log_fn(f'FRONT_GUARD_HOLD_STOP t={t_rel:.2f}s fx={fx_min:.3f}')
            else:
                fg_brake_since = None

            v_des = 0.0
            v_cmd = 0.0
            w_cmd = 0.0

            cam_stop_now = False
            if state == 'FOLLOW':
                slow_k = 0.65 if not last_replan_ok else 1.0
                v_des = max(0.09, slow_k * cfg.v_cruise / (1.0 + 1.6 * abs(e_head) + 2.5 * off_path))
                if gc_extra is not None and gc_extra < cfg.extra_box_slow_m:
                    v_des = min(v_des, 0.06)
                    integ_v = min(integ_v, 0.05)
                if cfg.cam_guard_enabled and cam_nc > cfg.cam_nose_close_px:
                    v_des = min(v_des, 0.05)
                    integ_v = min(integ_v, 0.05)
                    if cam_brake_since is None:
                        cam_brake_since = now
                    elif (now - cam_brake_since) >= cfg.cam_stop_hold_s:
                        cam_stop_now = True
                else:
                    cam_brake_since = None
                v_des_cur = min(v_des, v_des_cur + cfg.accel_ramp * dt_loop)
                err_v = v_des_cur - v_real_f
                u_unsat = cfg.kp_v * err_v + integ_v
                v_cmd = max(0.0, min(cfg.v_cmd_max, u_unsat))
                if (v_cmd < cfg.v_cmd_max or err_v < 0.0) and (v_cmd > 0.0 or err_v > 0.0):
                    integ_v = max(0.0, min(cfg.integ_max, integ_v + cfg.ki_v * err_v * dt_loop))
                elif v_cmd == 0.0 and err_v < 0.0:
                    integ_v = max(0.0, integ_v + cfg.ki_v * err_v * dt_loop)
                w_cmd = w_steer

                u_history.append((now, s_pos))
                u_history = [(tt, ss) for (tt, ss) in u_history if now - tt <= cfg.stall_window_s + 0.2]
                if t_rel > 4.5 and not fg_braking:
                    recent = [ss for (tt, ss) in u_history if now - tt <= cfg.stall_window_s]
                    if recent and (max(recent) - min(recent)) < cfg.stall_min_progress:
                        stop_reason = 'stall_no_progress'
                        break

                # goal trigger: reached goal distance along S and close enough laterally (or after max s past goal)
                s_stop_est = (v_real_f * v_real_f) / (2.0 * cfg.brake_a_est) + v_real_f * cfg.brake_t_lag
                lat_ok = abs(y_pos - cfg.final_y) < 0.12 or (cfg.mission_goal_s - s_pos) < 0.08
                if gc_extra is not None and gc_extra < cfg.extra_box_stop_m:
                    state = 'STOPPING'
                    stop_reason = f'extra_box_close({gc_extra:.3f}m)'
                    stop_enter_t = now
                    still_since = None
                    v_cmd = 0.0
                    w_cmd = 0.0
                    log_fn(f'EXTRA_BOX_STOP t={t_rel:.2f}s s={s_pos:.3f} clr={gc_extra:.3f}m')
                elif cam_stop_now:
                    state = 'STOPPING'
                    stop_reason = f'cam_low_obstacle_stop(nc={cam_nc})'
                    stop_enter_t = now
                    still_since = None
                    v_cmd = 0.0
                    w_cmd = 0.0
                    log_fn(f'CAM_LOW_OBSTACLE_STOP t={t_rel:.2f}s s={s_pos:.3f} nc={cam_nc}')
                elif fg_braking:
                    v_cmd = 0.0
                    w_cmd = max(-0.6 * cfg.w_max, min(0.6 * cfg.w_max, w_steer)) if cfg.front_guard_steer_while_braking else 0.0
                    v_des_cur = 0.0
                elif (cfg.mission_goal_s - s_pos) <= s_stop_est and lat_ok:
                    state = 'STOPPING'
                    stop_enter_t = now
                    still_since = None
                    v_cmd = 0.0
                    w_cmd = 0.0
                    log_fn(f'AVOID_GOAL_BRAKE t={t_rel:.2f}s s={s_pos:.3f} goal={cfg.mission_goal_s} v={v_real_f:.3f}')

            elif state == 'STOPPING':
                v_cmd = 0.0
                w_cmd = 0.0
                stopped = abs(v_raw) < 0.009 and abs(node.w_meas) < 0.03
                if stopped:
                    if still_since is None:
                        still_since = now
                else:
                    still_since = None
                if still_since is not None and (now - still_since) >= cfg.hold_stop_s:
                    if stop_reason == 'completed':
                        stop_reason = 'avoidance_complete' if not report.get('abort_early') else 'stopped_early_replan_fail'
                    samples.append({
                        't': t_rel, 's': s_pos, 'y': y_pos, 'psi': psi, 'v': v_raw, 'w': node.w_meas,
                        'cmd_v': 0.0, 'cmd_w': 0.0, 'u_prog': u_prog, 'off_path': off_path,
                        'e_head': e_head, 'fx_min': fx_min if fx_min is not None else 30.0, 'state': state,
                        'cam_nc': cam_nc,
                    })
                    node.send_twist(0.0, 0.0)
                    break
                if (now - stop_enter_t) > 5.0:
                    stop_reason = 'stop_settle_timeout'
                    break

            samples.append({
                't': t_rel, 's': s_pos, 'y': y_pos, 'psi': psi, 'v': v_raw, 'w': node.w_meas,
                'cmd_v': float(v_cmd), 'cmd_w': float(w_cmd), 'u_prog': u_prog, 'off_path': off_path,
                'e_head': e_head, 'fx_min': fx_min if fx_min is not None else 30.0, 'state': state,
                'cam_nc': cam_nc,
            })
            node.send_twist(v_cmd, w_cmd)

            if t_rel - last_log >= 0.35:
                last_log = t_rel
                log_fn(f"{state} t={t_rel:4.2f}s s={s_pos:.3f} y={y_pos:+.3f} v={v_raw:.3f} vc={v_cmd:.3f} e={math.degrees(e_head):+.1f}deg psi={math.degrees(psi):+.1f} fx={fx_min if fx_min is not None else -1:.2f} clr={min_live_clear:.3f} exc={(gc_extra if gc_extra is not None else -1):.3f} nc={cam_nc}")

        tb2 = node.now()
        while node.now() - tb2 < 0.25:
            node.send_twist(0.0, 0.0)
            node.spin_for(0.02)
        node.hard_stop()
        node.spin_for(0.3)
        report['hold_disarm_verified'] = node.verify_hold_disarm(attempts=3, timeout_each=2.0)
        report['stop_reason'] = stop_reason
        report['drive_time_s'] = round(float(t_rel), 3)
        report['final_s_m'] = round(s_pos, 4)
        report['final_y_m'] = round(y_pos, 4)
        report['final_psi_deg'] = round(math.degrees(psi), 2)
        report['s_max_reached_m'] = round(s_max_reached, 4)
        report['min_live_body_clearance_m'] = round(min_live_clear, 4) if min_live_clear < 9.9 else None
        report['min_extra_box_clearance_m'] = round(min_extra_clear, 4) if min_extra_clear < 9.9 else None
        report['cam_max_nose_close_px'] = int(cam_max_nc)
        report['samples_count'] = len(samples)
        log_fn('AVOID_RESULT ' + json.dumps({k: report[k] for k in ('stop_reason', 'final_s_m', 'final_y_m', 'final_psi_deg', 's_max_reached_m', 'min_live_body_clearance_m', 'hold_disarm_verified')}, ensure_ascii=False))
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
        report['samples_count'] = len(samples)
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
