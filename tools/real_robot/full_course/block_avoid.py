"""Lane-bounded reactive lidar bypass for roadworks (forward only).

Pure Python + NumPy, no ROS imports, no hardware calls, no external STL/file dependency.

Conventions (match track_full_core.py and lane_course):
  - Pose (pos_x, pos_y, pos_yaw): leading-axle position and ENU yaw in banner frame (yaw rad).
    Blocks straight travel direction is map west (-x), yaw ~ pi.
    'left' side of westward travel = map south (smaller y, yellow line side).
    'right' side of travel = map north (larger y, white line side).
  - pts_base: Nx2 (xb, yb) from node.get_scan_points_base(): xb forward from axle, yb left.

Integration in ROADWORKS (single lateral regulator: race follows path_xy via race.path):
  - Normal: active=True, backup=False, hold=False -> race.path replaced with Path(ba['path_xy'])
    on replace_path ticks; race.step drives it.
  - If blocked, hold still while checking for a clean forward plan. No automatic reverse.
"""
from dataclasses import dataclass
import itertools
import math

import numpy as np

BODY_CX = -0.0735
BODY_A = 0.1395
BODY_B = 0.11025
TAIL_BEHIND_AXLE = BODY_A - BODY_CX   # 0.213 m
NOSE_AHEAD_AXLE = BODY_A + BODY_CX    # 0.066 m

# Safe axle lateral bounds from banner STL inner edges of yellow/white lines (incl. chicane exit x=0.3..0.85)
X_TAB = np.asarray((-1.85, -1.8, -1.75, -1.7, -1.65, -1.6, -1.55, -1.5, -1.45, -1.4, -1.35, -1.3, -1.25, -1.2,
                    -1.15, -1.1, -1.05, -1.0, -0.95, -0.9, -0.85, -0.8, -0.75, -0.7, -0.65, -0.6, -0.55, -0.5,
                    -0.45, -0.4, -0.35, -0.3, -0.25, -0.2, -0.15, -0.1, -0.05, 0.0, 0.05, 0.1, 0.15, 0.2, 0.25,
                    0.3, 0.35, 0.4, 0.45, 0.5, 0.55, 0.6, 0.65, 0.7, 0.75, 0.8, 0.85), dtype=float)
Y_LO_TAB = np.asarray((1.5232, 1.5232, 1.5232, 1.5232, 1.5232, 1.5232, 1.5232, 1.5152, 1.5152, 1.5152, 1.5152, 1.5152,
                       1.5152, 1.5152, 1.5152, 1.5152, 1.5152, 1.5152, 1.5152, 1.5152, 1.5152, 1.5152, 1.5152, 1.5152,
                       1.5152, 1.5152, 1.5152, 1.5152, 1.5152, 1.5152, 1.5152, 1.5152, 1.5152, 1.5168, 1.5192, 1.5288,
                       1.5433, 1.5608, 1.5753, 1.5848, 1.5913, 1.5913, 1.5768, 1.5328, 1.4792, 1.4232, 1.3752, 1.3353,
                       1.3048, 1.2808, 1.28, 1.28, 1.28, 1.28, 1.28), dtype=float)
Y_HI_TAB = np.asarray((1.9167, 1.9167, 1.9167, 1.9167, 1.9167, 1.9167, 1.9247, 1.9247, 1.9247, 1.9247, 1.9247, 1.9247,
                       1.9247, 1.9247, 1.9247, 1.9247, 1.9247, 1.9247, 1.9247, 1.9247, 1.9247, 1.9247, 1.9247, 1.9247,
                       1.9247, 1.9247, 1.9247, 1.9247, 1.9247, 1.9247, 1.9247, 1.9247, 1.9247, 1.9228, 1.9207, 1.9108,
                       1.8967, 1.8792, 1.8653, 1.8553, 1.8493, 1.8493, 1.8453, 1.8393, 1.8293, 1.8133, 1.7928, 1.7673,
                       1.7368, 1.6968, 1.6488, 1.6, 1.6, 1.6, 1.6), dtype=float)
assert len(X_TAB) == len(Y_LO_TAB) == len(Y_HI_TAB) == 55


def wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def box_signed_clearance_vec(pts_xy, sx, sy, psi):
    if len(pts_xy) == 0:
        return 10.0
    c, s = math.cos(psi), math.sin(psi)
    bcx = sx + BODY_CX * c
    bcy = sy + BODY_CX * s
    dx = pts_xy[:, 0] - bcx
    dy = pts_xy[:, 1] - bcy
    u = dx * c + dy * s
    v = -dx * s + dy * c
    du = np.abs(u) - BODY_A
    dv = np.abs(v) - BODY_B
    outside = np.hypot(np.maximum(du, 0.0), np.maximum(dv, 0.0))
    return float(np.min(np.where((du < 0) & (dv < 0), -np.minimum(-du, -dv), outside)))


def lane_y_lo(x):
    return float(np.interp(x, X_TAB, Y_LO_TAB))


def lane_y_hi(x):
    return float(np.interp(x, X_TAB, Y_HI_TAB))


def _arc(x, y, r, a0, a1):
    n = int(abs(a1 - a0) * r / 0.04) + 1
    return [(x + r * math.cos(a), y + r * math.sin(a)) for a in np.linspace(a0, a1, n + 1)]


def roadworks_polyline(first):
    sign = {'left': 1, 'right': -1}.get(first or 'right', -1)
    peaks = [0.22, -0.20, -0.69, -1.18, -1.57]
    offsets = (0.0, 0.138, -0.138, 0.138, 0.0)
    pts = []
    for i, (start, end) in enumerate(zip(peaks, peaks[1:])):
        for t in np.linspace(0, 1, 36, endpoint=False):
            x = start + (end - start) * t
            off = offsets[i] + (offsets[i + 1] - offsets[i]) * (1 - math.cos(math.pi * t)) / 2
            pts.append((x, 1.72 + sign * off))
    pts.append((peaks[-1], 1.72))
    pts.extend(_arc(-1.60, 1.20, 0.52, math.pi / 2, math.pi))
    pts.extend(_arc(-1.60, 0.56, 0.52, math.pi, 1.5 * math.pi))
    return pts


def _merge_tail(first, merge_x=-1.90):
    pts = roadworks_polyline(first)
    best_i = min(range(len(pts)), key=lambda i: abs(pts[i][0] - merge_x) if (pts[i][1] > 1.3 and pts[i][0] < -1.6) else 1e9)
    return pts, best_i


@dataclass
class BlockAvoidConfig:
    lane_center_y: float = 1.72
    clearance_levels: tuple = (0.05, 0.042, 0.034)
    min_accept_gap_m: float = 0.028
    min_fb_bad_len_m: float = 0.05
    carry_min_gap_m: float = 0.022
    nose_margin_m: float = 0.04
    tail_margin_m: float = 0.045
    replan_period_s: float = 0.50
    speed_hint: float = 0.14
    lookahead_m: float = 0.15
    stop_without_plan_m: float = 0.28
    detect_range_m: float = 2.7
    detect_ahead_s: float = 2.35
    band_y_lo: float = 1.30
    band_y_hi: float = 2.12
    grid_cell_m: float = 0.04
    min_cluster_pts: int = 4
    merge_cluster_dx_m: float = 0.06
    merge_cluster_dy_m: float = 0.06
    assumed_depth_m: float = 0.16
    max_cluster_w_m: float = 0.36
    max_cluster_d_m: float = 0.45
    first_votes_needed: int = 6
    activation_x_min: float = -1.45
    activation_x_max: float = 1.35
    activation_y_min: float = 1.28
    active_states: tuple = ('ROADWORKS',)
    handoff_y: float = 1.12
    smooth_iters: int = 55
    max_side_combos: int = 6
    gap_reach_m: float = 0.30
    roll_len_m: float = 0.30
    roll_min_gap_m: float = 0.012
    pivot_wait_s: float = 0.6
    pivot_max_rad: float = 0.70
    pivot_min_gap_m: float = 0.008
    pivot_w: float = 0.30


class BlockAvoider:
    def __init__(self, cfg=None):
        self.cfg = cfg or BlockAvoidConfig()
        self.locks = []
        self.last_plan_t = None
        self.accepted_path = None
        self.last_min_gap = None
        self.last_fb_len = 0.0
        self.first_votes_side = None
        self.first_votes_count = 0
        self.first_locked = None
        self.done = False
        self.entry_sent = False
        self.require_clean = False
        self.blocked_since = None
        self.pivot_dir = 0

    def reset(self):
        self.__init__(self.cfg)

    def _map_points(self, pts_base, pos_x, pos_y, pos_yaw):
        pb = np.asarray(pts_base, dtype=float).reshape(-1, 2)
        if len(pb) == 0:
            return np.zeros(0), np.zeros(0)
        c, s = math.cos(pos_yaw), math.sin(pos_yaw)
        xb, yb = pb[:, 0], pb[:, 1]
        return pos_x + xb * c - yb * s, pos_y + xb * s + yb * c

    def _filter_map_cloud(self, wx, wy, pos_x, pts_base):
        pb = np.asarray(pts_base, dtype=float).reshape(-1, 2)
        if len(pb) == 0:
            return np.zeros((0, 2))
        rl = np.hypot(pb[:, 0] + 0.13, pb[:, 1])
        cfg = self.cfg
        s0 = -pos_x
        s_pt = -wx
        keep = ((rl < cfg.detect_range_m) & (pb[:, 0] > -0.22)
                & (wy > cfg.band_y_lo - 0.10) & (wy < cfg.band_y_hi + 0.10)
                & (s_pt > s0 - 0.15) & (s_pt < s0 + cfg.detect_ahead_s + 0.3))
        return np.column_stack((wx[keep], wy[keep]))

    def _extract_obstacles(self, cloud_map, pos_x):
        cfg = self.cfg
        s0 = -pos_x
        if len(cloud_map) == 0:
            return []
        m = ((cloud_map[:, 1] >= cfg.band_y_lo) & (cloud_map[:, 1] <= cfg.band_y_hi)
             & (cloud_map[:, 0] < pos_x + 0.10) & (cloud_map[:, 0] > pos_x - cfg.detect_ahead_s - 0.15))
        pts = cloud_map[m]
        if len(pts) < cfg.min_cluster_pts:
            return []
        cs = cfg.grid_cell_m
        cells = {}
        for p in pts:
            key = (int(math.floor(p[0] / cs)), int(math.floor(p[1] / cs)))
            cells.setdefault(key, []).append((p[0], p[1]))

        visited = set()
        clusters = []
        for start_k in list(cells.keys()):
            if start_k in visited:
                continue
            stack = [start_k]
            visited.add(start_k)
            comp_keys = []
            while stack:
                k = stack.pop()
                comp_keys.append(k)
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        nk = (k[0] + dx, k[1] + dy)
                        if nk in cells and nk not in visited:
                            visited.add(nk)
                            stack.append(nk)
            arr = np.array([p for k in comp_keys for p in cells[k]], dtype=float)
            if len(arr) >= cfg.min_cluster_pts:
                clusters.append(arr)

        merged = True
        while merged and len(clusters) > 1:
            merged = False
            out = []
            used = [False] * len(clusters)
            for i in range(len(clusters)):
                if used[i]:
                    continue
                a = clusters[i]
                used[i] = True
                ax0, ax1 = float(a[:, 0].min()), float(a[:, 0].max())
                ay0, ay1 = float(a[:, 1].min()), float(a[:, 1].max())
                for j in range(i + 1, len(clusters)):
                    if used[j]:
                        continue
                    b = clusters[j]
                    bx0, bx1 = float(b[:, 0].min()), float(b[:, 0].max())
                    by0, by1 = float(b[:, 1].min()), float(b[:, 1].max())
                    if (bx0 - ax1 <= cfg.merge_cluster_dx_m and ax0 - bx1 <= cfg.merge_cluster_dx_m
                            and by0 - ay1 <= cfg.merge_cluster_dy_m and ay0 - by1 <= cfg.merge_cluster_dy_m):
                        a = np.vstack((a, b))
                        ax0, ax1 = min(ax0, bx0), max(ax1, bx1)
                        ay0, ay1 = min(ay0, by0), max(ay1, by1)
                        used[j] = True
                        merged = True
                out.append(a)
            clusters = out

        obs = []
        for c in clusters:
            if len(c) < cfg.min_cluster_pts:
                continue
            w_x = float(np.percentile(c[:, 0], 97) - np.percentile(c[:, 0], 3))
            w_y = float(np.percentile(c[:, 1], 97) - np.percentile(c[:, 1], 3))
            if w_y > cfg.max_cluster_w_m or w_x > cfg.max_cluster_d_m:
                continue
            y_lo = float(np.percentile(c[:, 1], 3)) - 0.008
            y_hi = float(np.percentile(c[:, 1], 97)) + 0.008
            y_med = float(np.median(c[:, 1]))
            y_lo = min(y_lo, y_med - 0.055)
            y_hi = max(y_hi, y_med + 0.055)
            if y_hi < 1.46 or y_lo > 1.98:
                continue
            s_near = -float(np.percentile(c[:, 0], 92))
            depth = min(max(w_x, cfg.assumed_depth_m), 0.26)
            s_far = s_near + depth
            if s_far < s0 - 0.05 or s_near > s0 + cfg.detect_ahead_s:
                continue
            obs.append({
                's_near': s_near, 's_far': s_far, 'y_min': y_lo, 'y_max': y_hi,
                's_mid': 0.5 * (s_near + s_far), 'y_mid': 0.5 * (y_lo + y_hi),
                'side': None,
            })
        obs.sort(key=lambda o: o['s_near'])
        return obs[:3]

    def _obstacle_side_info(self, o, s0, cfg_clear):
        cfg = self.cfg
        s_lo = o['s_near'] - NOSE_AHEAD_AXLE - cfg.nose_margin_m
        s_hi = o['s_far'] + TAIL_BEHIND_AXLE + cfg.tail_margin_m
        xs_probe = np.linspace(-s_hi, -max(s_lo, s0 - 0.05), 12)
        band_lo = max(lane_y_lo(float(x)) for x in xs_probe)
        band_hi = min(lane_y_hi(float(x)) for x in xs_probe)
        cap_L = o['y_min'] - BODY_B - cfg_clear
        flr_R = o['y_max'] + BODY_B + cfg_clear
        ok_L = cap_L >= band_lo + 0.005
        ok_R = flr_R <= band_hi - 0.005
        room_L = cap_L - band_lo
        room_R = band_hi - flr_R
        pref = 'left' if o['y_mid'] > cfg.lane_center_y else 'right'
        if ok_L and ok_R:
            pref_c = pref if (pref == 'left' and room_L >= 0.05) or (pref == 'right' and room_R >= 0.05) else ('left' if room_L > room_R else 'right')
            choices = [pref_c, 'right' if pref_c == 'left' else 'left']
        elif ok_L:
            choices = ['left']
        elif ok_R:
            choices = ['right']
        else:
            choices = []
        return ok_L, ok_R, choices

    def _locked_side_for(self, o, used):
        best_li, best_d = None, 1e9
        for li, lk in enumerate(self.locks):
            if li in used:
                continue
            d = math.hypot(o['s_mid'] - lk['s_ref'], o['y_mid'] - lk['y_ref'])
            if d < 0.26 and abs(o['s_mid'] - lk['s_ref']) < 0.23 and d < best_d:
                best_d, best_li = d, li
        if best_li is not None:
            used.add(best_li)
            return self.locks[best_li]['side_name'], best_li
        return None, None

    def _plan_lateral(self, s0, y0, obs, cfg_clear, cloud_map):
        # Exact proven 60/60 lateral profile builder
        cfg = self.cfg
        full_rw, m_idx = _merge_tail('right')
        merge_pt = full_rw[m_idx]
        s_merge = -merge_pt[0]
        s_end = max(s_merge, s0 + 0.6)
        s_grid = np.arange(s0, s_end + 1e-6, 0.02)
        n = len(s_grid)

        lo = np.full(n, -10.0)
        hi = np.full(n, 10.0)
        lo_lane = np.array([lane_y_lo(-float(s)) for s in s_grid])
        hi_lane = np.array([lane_y_hi(-float(s)) for s in s_grid])

        for o in obs:
            s_lo = o['s_near'] - NOSE_AHEAD_AXLE - cfg.nose_margin_m
            s_hi = o['s_far'] + TAIL_BEHIND_AXLE + cfg.tail_margin_m
            if s_hi < s0:
                continue
            a = max(0, int(math.ceil((max(s_lo, s0) - s0) / 0.02 - 1e-6)))
            b = min(n - 1, int(math.floor((s_hi - s0) / 0.02 + 1e-6)))
            if b < a:
                continue
            if o['side'] == 'left':
                cap = o['y_min'] - BODY_B - cfg_clear
                hi[a:b + 1] = np.minimum(hi[a:b + 1], cap)
            else:
                flr = o['y_max'] + BODY_B + cfg_clear
                lo[a:b + 1] = np.maximum(lo[a:b + 1], flr)

        lo_tot = np.maximum(lo, lo_lane)
        hi_tot = np.minimum(hi, hi_lane)
        if np.any(lo_tot > hi_tot + 1e-6):
            return None

        target = np.full(n, cfg.lane_center_y)
        blend_start = max(s0, s_end - 0.85)
        m = s_grid >= blend_start
        t_b = np.clip((s_grid[m] - blend_start) / max(1e-6, s_end - blend_start), 0.0, 1.0)
        target[m] = cfg.lane_center_y + (merge_pt[1] - cfg.lane_center_y) * (0.5 - 0.5 * np.cos(math.pi * t_b))
        target = np.clip(target, lo_tot, hi_tot)

        y = np.clip(0.7 * target + 0.3 * y0, lo_tot, hi_tot)
        k = np.exp(-0.5 * (np.arange(-8, 9) / 3.0) ** 2)
        k /= k.sum()
        for _ in range(cfg.smooth_iters):
            ys = np.convolve(np.pad(y, 8, mode='edge'), k, mode='valid')
            y = np.clip(0.93 * ys + 0.07 * target, lo_tot, hi_tot)
        y0_cl = min(max(y0, lo_tot[0]), hi_tot[0])
        idx_a = np.arange(min(n, 14))
        w_a = (1.0 - idx_a / 13.0) ** 2 * 0.75
        y[:len(idx_a)] = np.clip(y[:len(idx_a)] * (1 - w_a) + y0_cl * w_a, lo_tot[:len(idx_a)], hi_tot[:len(idx_a)])

        prof_xy = np.column_stack((-s_grid, y))
        tail_pts = np.array(full_rw[m_idx:], dtype=float)
        s_join = max(s0, s_merge - 0.22)
        j_idx = int(np.argmin(np.abs(s_grid - s_join)))
        P0 = prof_xy[j_idx]
        P3 = np.array(merge_pt, dtype=float)
        p_hi = min(n - 1, j_idx + 2)
        p_lo = max(0, j_idx - 2)
        dx0, dy0 = prof_xy[p_hi, 0] - prof_xy[p_lo, 0], prof_xy[p_hi, 1] - prof_xy[p_lo, 1]
        n0 = math.hypot(dx0, dy0) or 1.0
        T0 = np.array([dx0 / n0, dy0 / n0])
        d_seg = tail_pts[min(len(tail_pts) - 1, 3)] - tail_pts[0]
        nt = math.hypot(d_seg[0], d_seg[1]) or 1.0
        T3 = np.array([d_seg[0] / nt, d_seg[1] / nt])
        dist = float(np.hypot(*(P3 - P0)))
        tt = np.linspace(0, 1, 12)[1:-1]
        h00 = 2 * tt ** 3 - 3 * tt ** 2 + 1
        h10 = tt ** 3 - 2 * tt ** 2 + tt
        h01 = -2 * tt ** 3 + 3 * tt ** 2
        h11 = tt ** 3 - tt ** 2
        bridge = (h00[:, None] * P0 + h10[:, None] * (0.85 * dist * T0)
                  + h01[:, None] * P3 + h11[:, None] * (0.85 * dist * T3))
        path_arr = np.vstack((prof_xy[:j_idx + 1], bridge, tail_pts))
        clean = [path_arr[0]]
        for p in path_arr[1:]:
            if math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) > 0.008:
                clean.append(p)
        path_arr = np.array(clean, dtype=float)
        min_gap, fb_len = self._path_metrics(path_arr, cloud_map)
        return path_arr, min_gap, fb_len

    def _path_metrics(self, path_arr, cloud_map):
        if len(cloud_map) == 0:
            return 10.0, 0.0
        d = np.r_[0.0, np.cumsum(np.hypot(np.diff(path_arr[:, 0]), np.diff(path_arr[:, 1])))]
        u_max = min(float(d[-1]), 3.0)
        uu = np.linspace(0.0, u_max, max(2, int(u_max / 0.025) + 1))
        xs = np.interp(uu, d, path_arr[:, 0])
        ys = np.interp(uu, d, path_arr[:, 1])
        psi = np.arctan2(np.gradient(ys), np.gradient(xs))
        c = np.cos(psi)[:, None]
        s = np.sin(psi)[:, None]
        px = xs[:, None]
        py = ys[:, None]
        wx = cloud_map[:, 0][None, :]
        wy = cloud_map[:, 1][None, :]
        bcx = px + BODY_CX * c
        bcy = py + BODY_CX * s
        ddx = wx - bcx
        ddy = wy - bcy
        u = ddx * c + ddy * s
        v = -ddx * s + ddy * c
        du = np.abs(u) - BODY_A
        dv = np.abs(v) - BODY_B
        clr = np.where((du < 0) & (dv < 0), -np.minimum(-du, -dv), np.hypot(np.maximum(du, 0.0), np.maximum(dv, 0.0)))
        min_g = float(np.min(clr))
        xb = (wx - px) * c + (wy - py) * s
        yb = -(wx - px) * s + (wy - py) * c
        fb_pt = (np.hypot(xb + 0.13, yb) < 0.35) & (xb > 0.0) & (np.abs(yb) < 0.095)
        fb_pose = np.any(fb_pt, axis=1)
        fb_len = float(np.sum(fb_pose) * (u_max / max(1, len(uu) - 1)))
        return min_g, fb_len

    def _detect_first(self, obs, pos_x, cloud_map=None):
        if self.first_locked is not None:
            return
        cand = None
        for o in obs:
            cx_w = -o['s_mid']
            if -0.65 < cx_w < 0.45 and abs(o['y_mid'] - self.cfg.lane_center_y) > 0.06:
                cand = 'right' if o['y_mid'] > self.cfg.lane_center_y else 'left'
                break
        if cand is None and cloud_map is not None and len(cloud_map) >= 6:
            m = (cloud_map[:, 0] > -0.50) & (cloud_map[:, 0] < 0.35) & (cloud_map[:, 1] > 1.34) & (cloud_map[:, 1] < 2.10)
            sub = cloud_map[m]
            if len(sub) >= 6:
                n_s = int(np.sum(sub[:, 1] < 1.61))
                n_n = int(np.sum(sub[:, 1] > 1.83))
                if n_s >= 6 and n_s >= 1.5 * max(1, n_n):
                    if float(np.ptp(sub[sub[:, 1] < 1.61, 1])) < 0.34:
                        cand = 'left'
                elif n_n >= 6 and n_n >= 1.5 * max(1, n_s):
                    if float(np.ptp(sub[sub[:, 1] > 1.83, 1])) < 0.34:
                        cand = 'right'
        if cand is not None and cand == self.first_votes_side:
            self.first_votes_count += 1
        elif cand is not None:
            self.first_votes_side = cand
            self.first_votes_count = 1
        else:
            self.first_votes_count = max(0, self.first_votes_count - 1)
        if self.first_votes_count >= self.cfg.first_votes_needed:
            self.first_locked = self.first_votes_side

    def _ret(self, **kw):
        d = {
            'active': True, 'plan_ok': True, 'replace_path': False,
            'path_xy': [(float(p[0]), float(p[1])) for p in self.accepted_path] if self.accepted_path is not None else None,
            'backup': False, 'pivot': False, 'hold': False, 'v_des': None, 'w_des': None,
            'speed_hint': self.cfg.speed_hint, 'first_side': self.first_locked, 'done': self.done,
            'min_gap': self.last_min_gap if self.last_min_gap is not None else 10.0,
            'min_gap_now': 10.0, 'fb_len': self.last_fb_len, 'front_min_xb': 10.0,
            'obs_count': 0, 'sides': [], 'carried': False, 'reason': '',
        }
        d.update(kw)
        return d

    def step(self, pos_x, pos_y, pos_yaw, pts_base, state, now):
        cfg = self.cfg
        pos_x, pos_y, pos_yaw, now = float(pos_x), float(pos_y), float(pos_yaw), float(now)
        s0 = -pos_x

        if pts_base is not None and len(pts_base):
            wx, wy = self._map_points(pts_base, pos_x, pos_y, pos_yaw)
            cloud_map = self._filter_map_cloud(wx, wy, pos_x, pts_base)
            pb = np.asarray(pts_base, dtype=float).reshape(-1, 2)
            d_lid = np.hypot(pb[:, 0] + 0.13, pb[:, 1])
            fb_now = bool(np.any((d_lid < 0.35) & (pb[:, 0] > 0.0) & (np.abs(pb[:, 1]) < 0.095)))
            sel = (np.abs(pb[:, 1]) < 0.095) & (pb[:, 0] > 0.0)
            fx_min = float(np.min(pb[sel, 0])) if np.any(sel) else 30.0
        else:
            cloud_map = np.zeros((0, 2))
            fb_now = False
            fx_min = 30.0

        obs = self._extract_obstacles(cloud_map, pos_x)
        if pos_y > 1.2 and -0.55 < pos_x < 1.85:
            self._detect_first(obs, pos_x, cloud_map)

        if state not in ('BUMPS_ZIGZAG', 'ROADWORKS') or pos_y < cfg.activation_y_min:
            self.done = self.done or (state in ('APPROACH_BAY', 'TURN_IN', 'PARK_IN', 'PARK_HOLD', 'REVERSE', 'TURN_OUT', 'TO_GATE', 'WAIT_GATE', 'FINISH', 'DONE'))
            return self._inactive('state_outside', fx_min, obs)
        if pos_y < cfg.handoff_y and pos_x < -1.55:
            self.done = True
        if self.done:
            return self._inactive('bypass_done_handoff', fx_min, obs)
        if state not in cfg.active_states:
            return self._inactive('not_in_active_state', fx_min, obs)

        min_gap_now = box_signed_clearance_vec(cloud_map, pos_x, pos_y, pos_yaw) if len(cloud_map) else 10.0
        in_region = (cfg.activation_x_min <= pos_x <= cfg.activation_x_max and pos_y > cfg.activation_y_min)
        if not in_region:
            return self._inactive('x_outside_zone', fx_min, obs)

        # A rear lidar strip cannot certify clearance of the tail during reversal.
        if fb_now or pts_base is None or not len(pts_base):
            self.require_clean = True
            self.accepted_path = None
            self.last_plan_t = None
            return self._blocked(pts_base, now, fx_min, 'hold_front_or_scan')

        # Forward plan
        need_plan = (self.accepted_path is None or self.last_plan_t is None
                     or (now - self.last_plan_t) >= cfg.replan_period_s)
        replace_path = False
        carried = False
        reason = 'between_replans'
        min_gap = self.last_min_gap if self.last_min_gap is not None else 10.0
        fb_len = self.last_fb_len
        path_ok_now = (self.accepted_path is not None and min_gap >= cfg.carry_min_gap_m and fb_len <= 0.10)
        sides_now = [o['side'] for o in obs if o.get('side')]

        if need_plan:
            self.last_plan_t = now
            combos_per_obs = []
            used = set()
            for o in obs:
                lk_side, lk_i = self._locked_side_for(o, used)
                ok_L, ok_R, choices = self._obstacle_side_info(o, s0, cfg.clearance_levels[0])
                if lk_side is not None:
                    o['side'] = lk_side
                    combos_per_obs.append([lk_side])
                else:
                    o['side'] = choices[0] if choices else ('left' if o['y_mid'] > cfg.lane_center_y else 'right')
                    combos_per_obs.append(choices if choices else [o['side']])
            all_combos = list(itertools.product(*combos_per_obs)) if combos_per_obs else [()]
            all_combos.sort(key=lambda comb: sum(0 if c == o['side'] else 1 for c, o in zip(comb, obs)))
            all_combos = all_combos[:cfg.max_side_combos]

            best = None
            for cfg_clear in cfg.clearance_levels:
                for comb in all_combos:
                    obs_try = []
                    ok_all = True
                    for o, side in zip(obs, comb):
                        ot = dict(o)
                        ot['side'] = side
                        ok_L, ok_R, _ = self._obstacle_side_info(ot, s0, cfg_clear)
                        if not (ok_L if side == 'left' else ok_R):
                            ok_all = False
                            break
                        obs_try.append(ot)
                    if not ok_all or len(obs_try) != len(obs):
                        continue
                    res = self._plan_lateral(s0, pos_y, obs_try, cfg_clear, cloud_map)
                    if res is None:
                        continue
                    p_arr, mg, fbl = res
                    if mg >= cfg.min_accept_gap_m and fbl <= cfg.min_fb_bad_len_m:
                        key = (-min(fbl, 0.6), min(mg, 0.10))
                        if best is None or key > best[0]:
                            best = (key, (p_arr, mg, fbl, obs_try))
                if best is not None:
                    break

            if best is not None:
                cand = best[1]
                self.accepted_path = cand[0]
                self.last_min_gap = min_gap = cand[1]
                self.last_fb_len = fb_len = cand[2]
                replace_path = True
                path_ok_now = True
                sides_now = [o['side'] for o in cand[3]]
                self.locks = [{'s_ref': o['s_mid'], 'y_ref': o['y_mid'], 'side_name': ot_c['side'], 'miss': 0}
                              for o, ot_c in zip(obs, cand[3])]
                reason = 'replan_clean'
            elif self.accepted_path is not None:
                mg_old, fb_old = self._path_metrics(self.accepted_path, cloud_map)
                min_gap, fb_len = mg_old, fb_old
                if mg_old >= cfg.carry_min_gap_m and fb_old <= 0.12:
                    self.last_min_gap = min_gap
                    self.last_fb_len = fb_len
                    path_ok_now = True
                    carried = True
                    reason = 'carried_prev'
                else:
                    path_ok_now = False
                    self.accepted_path = None
                    self.require_clean = True
                    reason = 'path_stale'
            else:
                path_ok_now = False
                reason = 'no_clean_plan'

        if path_ok_now and not fb_now:
            self.require_clean = False
            v_des, w_des = self._pure_pursuit(self.accepted_path, pos_x, pos_y, pos_yaw, cfg.speed_hint, cfg.lookahead_m)
            need = cfg.roll_min_gap_m + (0.008 if self.pivot_dir else 0.0)
            if self._rollout_gap(pts_base, pos_x, pos_y, pos_yaw) < need:
                return self._blocked(pts_base, now, fx_min, 'hold_rollout', w_des)
            self.blocked_since = None
            self.pivot_dir = 0
            return self._ret(replace_path=replace_path, v_des=v_des, w_des=w_des, min_gap=min_gap,
                             min_gap_now=min_gap_now, fb_len=fb_len, front_min_xb=fx_min,
                             obs_count=len(obs), sides=sides_now, carried=carried, reason=reason)

        if fx_min < cfg.stop_without_plan_m:
            self.require_clean = True
        if self.require_clean:
            return self._ret(hold=True, v_des=0.0, w_des=0.0, min_gap=min_gap,
                             front_min_xb=fx_min, reason='hold_' + reason)

        # The default right-first lead cuts across the inside of the chicane.
        # Use the known lane only on approach, before any accepted lidar plan.
        if (not self.entry_sent and self.first_locked == 'right'
                and 0.45 <= pos_x <= 0.62 and pos_y > 1.34 and fx_min > 0.60):
            path = self._entry_right(pos_x, pos_y)
            prefix = np.asarray([p for p in path if p[0] >= -0.09])
            gap, blocked = self._path_metrics(prefix, cloud_map)
            if gap >= cfg.min_accept_gap_m and blocked == 0:
                self.entry_sent = True
                return self._ret(path_xy=path, replace_path=True, front_min_xb=fx_min,
                                 min_gap=gap, reason='entry_right')
        return self._inactive('yield_to_race_' + reason, fx_min, obs)

    def _rollout_gap(self, pts_base, x, y, yaw):
        # Body clearance along the motion from the real heading, all lidar points.
        cfg = self.cfg
        pb = np.asarray(pts_base, dtype=float).reshape(-1, 2)
        pb = pb[np.hypot(pb[:, 0], pb[:, 1]) < 0.9]
        if len(pb) == 0:
            return 10.0
        c, s = math.cos(yaw), math.sin(yaw)
        cloud = np.column_stack((x + pb[:, 0] * c - pb[:, 1] * s, y + pb[:, 0] * s + pb[:, 1] * c))
        gap, ds = 10.0, 0.03
        for _ in range(int(cfg.roll_len_m / ds)):
            v, w = self._pure_pursuit(self.accepted_path, x, y, yaw, cfg.speed_hint, cfg.lookahead_m)
            dt = ds / max(0.08, v)
            yaw += max(-0.7, min(0.7, w)) * dt
            x += ds * math.cos(yaw)
            y += ds * math.sin(yaw)
            gap = min(gap, box_signed_clearance_vec(cloud, x, y, yaw))
        return gap

    def _pivot_angle(self, pb, sign):
        # Smallest on-the-spot turn that frees the nose without touching anything.
        cfg = self.cfg
        for a in np.arange(0.05, cfg.pivot_max_rad + 1e-6, 0.05):
            if box_signed_clearance_vec(pb, 0.0, 0.0, sign * a) < cfg.pivot_min_gap_m:
                return None
            c, s = math.cos(sign * a), math.sin(sign * a)
            xb, yb = pb[:, 0] * c + pb[:, 1] * s, -pb[:, 0] * s + pb[:, 1] * c
            if not np.any((np.hypot(xb + 0.13, yb) < 0.37) & (xb > 0.0) & (np.abs(yb) < 0.11)):
                return float(a)
        return None

    def _blocked(self, pts_base, now, fx_min, reason, w_hint=0.0):
        # Stop first, then turn gently on the spot if the whole body has room. Never reverses.
        if self.blocked_since is None:
            self.blocked_since = now
        hold = dict(hold=True, v_des=0.0, w_des=0.0, front_min_xb=fx_min, reason=reason)
        if pts_base is None or not len(pts_base) or now - self.blocked_since < self.cfg.pivot_wait_s:
            return self._ret(**hold)
        pb = np.asarray(pts_base, dtype=float).reshape(-1, 2)
        pb = pb[np.hypot(pb[:, 0], pb[:, 1]) < 0.9]
        if self.pivot_dir and self._pivot_angle(pb, self.pivot_dir) is None:
            self.pivot_dir = 0
        if not self.pivot_dir:
            if abs(w_hint) > 0.05:
                sign = 1 if w_hint > 0 else -1
                if self._pivot_angle(pb, sign) is not None:
                    self.pivot_dir = sign
            if not self.pivot_dir:
                opts = [(a, sg) for sg in (1, -1) for a in [self._pivot_angle(pb, sg)] if a is not None]
                if opts:
                    self.pivot_dir = min(opts)[1]
        if not self.pivot_dir:
            return self._ret(**hold)
        return self._ret(pivot=True, v_des=0.0, w_des=self.pivot_dir * self.cfg.pivot_w,
                         front_min_xb=fx_min, reason=reason.replace('hold', 'pivot'))

    @staticmethod
    def _entry_right(x, y):
        # Centre the axle through the yellow kink, then ease left for the white box.
        route = roadworks_polyline('right')
        peak = next(i for i, p in enumerate(route) if p[0] <= -0.199)
        crest = lane_y_lo(0.21) + 0.085
        def segment(x0, y0, x1, y1):
            return [(x0+(x1-x0)*t, y0+(y1-y0)*t*t*(3-2*t))
                    for t in np.linspace(0.0, 1.0, 24, endpoint=False)]
        return (segment(x, y, 0.21, crest)
                + segment(0.21, crest, -0.09, route[peak][1])
                + [(-0.09, route[peak][1])] + route[peak:])

    @staticmethod
    def _pure_pursuit(path_arr, x, y, yaw, speed, lookahead):
        seg = np.diff(path_arr, axis=0)
        seg_l2 = np.maximum(np.sum(seg ** 2, axis=1), 1e-9)
        dx = x - path_arr[:-1, 0]
        dy = y - path_arr[:-1, 1]
        frac = np.clip((dx * seg[:, 0] + dy * seg[:, 1]) / seg_l2, 0.0, 1.0)
        cx = path_arr[:-1, 0] + frac * seg[:, 0]
        cy = path_arr[:-1, 1] + frac * seg[:, 1]
        i = int(np.argmin((x - cx) ** 2 + (y - cy) ** 2))
        s_cum = np.r_[0.0, np.cumsum(np.sqrt(seg_l2))]
        prog = min(s_cum[-1], s_cum[i] + frac[i] * math.sqrt(seg_l2[i]))
        target = min(s_cum[-1] - 1e-4, prog + lookahead)
        idx = int(min(max(0, np.searchsorted(s_cum, target) - 1), len(seg) - 1))
        direction = seg[idx] / math.sqrt(seg_l2[idx])
        txx = path_arr[idx, 0] + direction[0] * (target - s_cum[idx])
        tyy = path_arr[idx, 1] + direction[1] * (target - s_cum[idx])
        ddx, ddy = txx - x, tyy - y
        c, s = math.cos(yaw), math.sin(yaw)
        lateral = ddy * c - ddx * s
        curvature = 2.0 * lateral / max(0.0025, ddx * ddx + ddy * ddy)
        v = max(0.0, min(abs(speed), 1.06 / max(0.01, abs(curvature))))
        return float(v), float(v * curvature)

    def _inactive(self, reason, fx_min, obs=None):
        return {
            'active': False, 'plan_ok': False, 'replace_path': False, 'path_xy': None,
            'backup': False, 'pivot': False, 'hold': False, 'v_des': None, 'w_des': None,
            'speed_hint': self.cfg.speed_hint, 'first_side': self.first_locked, 'done': self.done,
            'min_gap': self.last_min_gap if self.last_min_gap is not None else 10.0,
            'min_gap_now': 10.0, 'fb_len': 0.0, 'front_min_xb': fx_min,
            'obs_count': len(obs) if obs else 0, 'sides': [], 'carried': False, 'reason': reason,
        }

    update = step
