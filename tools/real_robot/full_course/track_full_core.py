"""Full-course real-robot runner core wrapping unmodified sim Race/course/Perception (no ROS imports)."""
from dataclasses import dataclass, asdict
import json
import math
import os

import cv2
import numpy as np

from types import SimpleNamespace

from lane_course.race import Race, Speeds, STOP
from lane_course import course
from lane_course.observations import Perception, laser_points
from block_avoid import BlockAvoider


@dataclass
class FullCourseConfig:
    # Speeds profile (desired ground speed m/s passed to Race)
    speed_sprint: float = 0.38
    speed_cruise: float = 0.23
    speed_zigzag: float = 0.17
    speed_slalom: float = 0.16
    speed_parking: float = 0.16
    # outer FF + PI on ground speed — smooth v_cmd slew (no bang-bang to 0 that flips direction relays!)
    k_vff: float = 2.8
    kp_v: float = 2.0
    ki_v: float = 0.8
    integ_max: float = 0.25
    v_cmd_fwd_max: float = 1.35
    v_cmd_rev_max: float = 0.45
    accel_ramp: float = 1.2
    decel_ramp: float = 1.0
    sprint_brake_a: float = 0.20
    sprint_advance_m: float = 0.03   # place leading axle squarely on yellow stripe x=1.355 inside [1.12,1.48]
    v_creep_min: float = 0.11
    v_cmd_slew_rate: float = 6.0
    # gentle curvature FF + light yaw-rate damping (avoids fighting Pixhawk inner ATC_STR_RAT PID)
    w_ff: float = 1.45
    w_fb: float = 0.25
    w_max_drive: float = 0.85
    w_max_turn: float = 0.65
    w_turn_min_cmd: float = 0.28
    w_max_reverse: float = 0.35
    # safety corridor guards
    max_cross_track_m: float = 0.45
    map_x_bounds: tuple = (-2.75, 2.85)
    map_y_bounds: tuple = (-2.55, 2.55)
    min_front_sprint_m: float = 0.30
    # odometry & ICP lidar
    use_lidar_icp: bool = False
    gate_min_hold_s: float = 3.1
    gate_stop_shift_m: float = 0.06   # stop ~6 cm further east from GATE_STOP for odometry-error margin
    icp_max_step_m: float = 0.12
    start_s0: float = 0.0            # robot leading axle initial S offset relative to start line x=-1.42 (negative if behind)
    start_y0: float = 0.0            # initial lateral offset relative to start lane center y=-1.74
    # green pole detection
    green_box: tuple = ()            # explicit (x0,y0,x1,y1) or auto-located pre-arm
    auto_search: tuple = (20, 100, 185, 185)
    red_to_green_dy: int = 20
    green_excess_thresh: float = 12.0
    green_min_pixels: int = 5
    green_jump_min: float = 20.0
    green_abs_peak_min: float = 22.0
    # prearm / timing / safety
    prearm_wait_s: float = 40.0
    countdown_s: float = 2.0
    min_front_before_arm_m: float = 2.0
    wait_green_stable_s: float = 0.6
    wg_cam_diff_max: float = 12.0
    sprint_k_y: float = 3.0
    sprint_k_psi: float = 1.2
    sprint_k_wd: float = 0.6
    sprint_w_max: float = 0.35
    max_drive_s: float = 255.0
    max_state_s: float = 75.0        # safety per-state timeout (except WAIT_GREEN handled by its own and gate)
    max_wait_gate_s: float = 40.0
    max_wait_green_s: float = 150.0
    stop_file: str = '/home/orangepi/STOP_TRACK_FULL'
    imu_low_g: float = 2.8
    imu_high_g: float = 28.0
    gyro_xy_max: float = 5.5


def wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def polyline_min_dist(xy, x, y):
    if xy is None or len(xy) < 2:
        return 0.0
    ax, ay = xy[:-1, 0], xy[:-1, 1]
    bx, by = xy[1:, 0], xy[1:, 1]
    dx, dy = bx - ax, by - ay
    l2 = np.maximum(dx * dx + dy * dy, 1e-12)
    t = np.clip(((x - ax) * dx + (y - ay) * dy) / l2, 0.0, 1.0)
    px, py = ax + t * dx, ay + t * dy
    return float(np.min(np.hypot(px - x, py - y)))


def green_excess_map(frame_bgr):
    f = frame_bgr.astype(np.float32)
    b, g, r = f[:, :, 0], f[:, :, 1], f[:, :, 2]
    return cv2.blur(g - np.maximum(r, b), (3, 3))


def auto_locate_green_box(frames_bgr, cfg):
    if cfg.green_box and len(cfg.green_box) == 4:
        return tuple(int(v) for v in cfg.green_box), {'mode': 'manual'}
    mean = np.mean(np.stack([f.astype(np.float32) for f in frames_bgr[-6:]], axis=0), axis=0)
    ax0, ay0, ax1, ay1 = cfg.auto_search
    sub = mean[ay0:ay1, ax0:ax1]
    b, g, r = sub[:, :, 0], sub[:, :, 1], sub[:, :, 2]
    # red lens with dark housing around it (filter out bright red clothes)
    red_m = ((r > 115.0) & ((r - g) > 35.0) & ((r - b) > 35.0)).astype(np.uint8)
    n, labels, stats, cents = cv2.connectedComponentsWithStats(red_m)
    cands = []
    for k in range(1, n):
        area = int(stats[k, cv2.CC_STAT_AREA])
        if area < 4 or area > 35:
            continue
        bw, bh = int(stats[k, cv2.CC_STAT_WIDTH]), int(stats[k, cv2.CC_STAT_HEIGHT])
        if bw > 14 or bh > 14:
            continue
        cx, cy = float(cents[k][0] + ax0), float(cents[k][1] + ay0)
        if not (25.0 <= cx <= 165.0 and 108.0 <= cy <= 162.0):
            continue
        # dark housing surround check (signal housing is dark brown/black ~41 gray, clothes/walls brighter)
        rx0, rx1 = max(0, int(cx)-9), min(mean.shape[1], int(cx)+10)
        ry0, ry1 = max(0, int(cy)-9), min(mean.shape[0], int(cy)+10)
        ring_gray = float(mean[ry0:ry1, rx0:rx1].mean())
        if ring_gray > 62.0:
            continue
        # prefer compact LED near typical pole position (x ~ 65), penalize larger diffuse patches
        score = -0.6 * abs(area - 14.0) - 0.35 * math.hypot(cx - 65.0, cy - 134.0)
        cands.append((score, cx, cy, area, ring_gray))
    if cands:
        cands.sort(key=lambda t: t[0], reverse=True)
        _, rx, ry, area, rg = cands[0]
        bx, ry_i = int(round(rx)), int(round(ry))
        dy = cfg.red_to_green_dy
        box = (max(0, bx - 7), max(0, ry_i + dy - 5), min(mean.shape[1], bx + 7), max(0, ry_i + dy + 6))
        return box, {'mode': 'below_red_lens_track', 'red_center': [round(rx, 1), round(ry, 1)],
                     'red_area': area, 'surround_mean': round(rg, 1), 'box': list(box), 'dy': dy}

    # fallback: direct lit green blob near model position (if pole already green)
    ex = green_excess_map(mean)
    sub_ex = ex[ay0:ay1, ax0:ax1]
    gmean = mean[:, :, 1][ay0:ay1, ax0:ax1]
    gm = ((sub_ex > 16.0) & (gmean > 165.0)).astype(np.uint8)
    n2, l2, s2, c2 = cv2.connectedComponentsWithStats(gm)
    best = None
    for k in range(1, n2):
        area = int(s2[k, cv2.CC_STAT_AREA])
        if 5 <= area <= 100:
            cx, cy = float(c2[k][0] + ax0), float(c2[k][1] + ay0)
            d = math.hypot(cx - 201.0, cy - 191.0)
            if best is None or d < best[0]:
                best = (d, cx, cy, area)
    if best is not None:
        _, gx, gy, area = best
        bx, by = int(round(gx)), int(round(gy))
        box = (max(0, bx - 6), max(0, by - 5), min(mean.shape[1], bx + 6), min(mean.shape[0], by + 5))
        return box, {'mode': 'direct_green_blob', 'green_center': [round(gx, 1), round(gy, 1)], 'box': list(box)}
    return None, {'reason': 'pole_not_found_in_auto_search'}


def icp_step(cur, prev, yaw_guess=0.0, iters=8, n_max=240):
    if cur is None or prev is None or len(cur) < 40 or len(prev) < 40:
        return None
    if len(cur) > n_max:
        cur = cur[np.linspace(0, len(cur)-1, n_max).astype(int)]
    th = yaw_guess
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    t = np.zeros(2)
    for _ in range(iters):
        src_t = (cur @ R.T) + t
        # nearest neighbors in chunks of 60 to limit memory
        best_j = np.empty(len(src_t), dtype=np.int32)
        best_d2 = np.empty(len(src_t), dtype=np.float64)
        for i0 in range(0, len(src_t), 60):
            chunk = src_t[i0:i0+60]
            d2 = np.sum((chunk[:, None, :] - prev[None, :, :])**2, axis=2)
            best_j[i0:i0+60] = np.argmin(d2, axis=1)
            best_d2[i0:i0+60] = np.min(d2, axis=1)
        cut = float(np.percentile(best_d2, 72))
        keep = best_d2 <= max(cut, 1e-6)
        if int(np.count_nonzero(keep)) < 30:
            return None
        A = src_t[keep]
        B = prev[best_j[keep]]
        ca, cb = A.mean(axis=0), B.mean(axis=0)
        H = (A - ca).T @ (B - cb)
        U, _, Vt = np.linalg.svd(H)
        Rn = Vt.T @ U.T
        if np.linalg.det(Rn) < 0:
            Vt[-1, :] *= -1
            Rn = Vt.T @ U.T
        tn = cb - Rn @ ca
        t = Rn @ t + tn
        R = Rn @ R
    dth = math.atan2(R[1, 0], R[0, 0])
    return float(t[0]), float(t[1]), float(dth)


class LocalMapPosition:
    """Provides pose in banner map frame matching sim Position interface."""

    def __init__(self, cfg):
        self.x = course.START[0] + cfg.start_s0
        self.y = course.START[1] + cfg.start_y0
        self.yaw = 0.0
        self.s_off = cfg.start_s0
        self.y_off = cfg.start_y0

    def update(self, s_local, y_local, psi):
        self.x = course.START[0] + self.s_off + s_local
        self.y = course.START[1] + self.y_off + y_local
        self.yaw = wrap_pi(psi)

    def pose(self):
        return self.x, self.y, self.yaw


class RealPerception(Perception):
    def __init__(self, green_eval):
        super().__init__()
        self._green_eval = green_eval

    def camera(self, rgb):
        ok = bool(self._green_eval())
        self.scene.green = bool(self.signal.vote(ok))


def tape_clearance(frame):
    """Signed steering trim for a near edge on our 4:3 camera. Positive is left."""
    if frame is None or frame.ndim != 3 or frame.shape[1]*3 != frame.shape[0]*4:
        return 0.0
    small = cv2.resize(frame, (320,240), interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
    votes = []
    for sign in (-1, 1):
        trace = []
        for y in range(126, 189, 3):
            # Search from the road centre outwards. Require a bright tape,
            # a dark border, and bright runoff. Reject transverse markings.
            ix = np.arange(160, 320) if sign == 1 else np.arange(159, -1, -1)
            g = gray[y, ix]
            h,s,v = hsv[y, ix].T
            tape = ((s < 80) & (v > 145)) if sign == 1 else ((h >= 12) & (h <= 43) & (s > 55) & (v > 140))
            starts = np.flatnonzero(tape[1:] & ~tape[:-1])+1
            for x in starts:
                if x < 8 or x > 139 or g[x-6:x].mean() > 135:
                    continue
                ends = np.flatnonzero(~tape[x:])
                if not ends.size or not 2 <= ends[0] <= 36:
                    continue
                j=x+ends[0]
                if j+8 >= len(g) or min(g[j:j+5])>140 or max(g[j+5:j+35])<155:
                    continue
                trace.append((y,x))
                break
        if len(trace)<5:
            continue
        rows, offsets = np.array(trace).T
        slope, intercept = np.polyfit(rows,offsets,1)
        if abs(slope)>3.6 or np.median(abs(offsets-slope*rows-intercept))>5:
            continue
        votes.append(sign * float(np.clip((100-(slope*154+intercept))/65,0,1)))
    return votes[0] if len(votes)==1 else 0.0


def edge_trim(previous, current, age, state, forward):
    if (state != 'BUMPS_ZIGZAG' or not forward or not 0 < age <= 0.20
            or previous * current <= 0 or abs(previous-current)>0.45):
        return 0.0
    return 0.12 * math.copysign(min(abs(current),abs(previous),1.0),current)


def yellow_tape_push(frame_bgr):
    """Strong lateral push [0..1.2] rad/s to steer AWAY from yellow line on robot's left (camera-based)."""
    if frame_bgr is None or frame_bgr.ndim != 3 or frame_bgr.shape[0] < 60:
        return 0.0, None, None
    small = cv2.resize(frame_bgr, (320, 240), interpolation=cv2.INTER_AREA)
    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    h, s, v = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    m = (h >= 11) & (h <= 30) & (s >= 50) & (v >= 115)
    f2 = 280.493687 * 0.5
    cp, sp = math.cos(0.27807506), math.sin(0.27807506)
    near_y, mid_y = [], []
    for vv in range(106, 198, 3):
        us = np.where(m[vv, :172])[0]
        if len(us) == 0:
            continue
        sp_idx = np.where(np.diff(us) > 3)[0]
        runs = [rr for rr in np.split(us, sp_idx + 1) if 2 <= len(rr) <= 30]
        if not runs:
            continue
        gr = runs[0]
        uc = float(np.mean(gr))
        xc = (uc - 160.0) / f2
        yc = (vv - 120.0) / f2
        z_r = -sp - yc * cp
        if abs(z_r) < 1e-6:
            continue
        t = -0.126517915 / z_r
        if t <= 0:
            continue
        xb = 0.01287913 + t * (cp - yc * sp)
        yb = t * (-xc)
        if 0.15 <= xb <= 0.34 and yb >= 0.14:
            near_y.append(yb)
        elif 0.34 < xb <= 0.56 and yb >= 0.14:
            mid_y.append(yb)
    yb_near = float(np.median(near_y)) if len(near_y) >= 2 else None
    yb_mid = float(np.median(mid_y)) if len(mid_y) >= 2 else None
    push1 = max(0.0, 6.5 * (0.34 - yb_near)) if yb_near is not None else 0.0
    push2 = max(0.0, 4.8 * (0.31 - yb_mid)) if yb_mid is not None else 0.0
    push = min(1.2, max(push1, push2))
    return push, yb_near, yb_mid


def road_view(frame):
    # This banner has a dark driving surface and pale runoff. Ignore top captions.
    if frame is None or frame.ndim != 3 or min(frame.shape[:2]) < 64:
        return True, 1.0
    gray = cv2.cvtColor(cv2.resize(frame, (160,120), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
    near = gray[83:112,44:116]
    if np.mean((near > 18) & (near < 155)) < 0.62:
        return True, 1.0
    # Compare visible road margin in near and farther bands, without guessing
    # the steering direction from a single tape or construction block.
    edge = max(float(np.mean(gray[y:z,x:x+32] >= 155))
               for y,z in ((70,83),(83,110)) for x in (24,104))
    return False, min(1.0, max(0.0, (edge-0.10)/0.55))


def release_drag(integral, target, measured, dt):
    # A previous straight can leave the PI at its negative limit. Release
    # only braking memory, only after the rover has fallen below target.
    if integral < 0 and 0 <= measured < target and target > 0:
        return integral * math.exp(-dt / 0.18)
    return integral


def bend_fault(v, w, desired_v, desired_w):
    """Reject invalid feedback and unsafe rotation on bends."""
    if not all(map(math.isfinite, (v, w, desired_v, desired_w))):
        return "invalid_bend_feedback"
    if abs(w) > 1.45:
        return "yaw_overspeed"
    if abs(desired_w) > 0.35 and abs(w) > 0.85 and w * desired_w < 0:
        return None  # non-fatal transient reversal
    return None


def run_full_race(node, cfg, log_fn=None):
    if log_fn is None:
        log_fn = lambda msg: print(msg, flush=True)

    report = {'config': asdict(cfg), 'notes': [], 'state_log': [], 'metrics': {}}
    samples = []
    t0 = None
    race = Race(Speeds(sprint=cfg.speed_sprint, cruise=cfg.speed_cruise,
                       zigzag=min(cfg.speed_zigzag, 0.14), slalom=min(cfg.speed_slalom, 0.14), parking=cfg.speed_parking))
    block_avoider = BlockAvoider()

    green_state = {'box': None, 'base_peak': 0.0}

    def eval_green_now():
        box = green_state['box']
        if box is None:
            return False
        f = node.get_camera_frame()
        if f is None:
            return False
        gr = green_excess_map(f)
        x0, y0, x1, y1 = box
        sub = gr[y0:y1, x0:x1]
        if sub.size == 0:
            return False
        peak = float(np.max(sub))
        n_px = int(np.count_nonzero(sub > cfg.green_excess_thresh))
        if peak >= cfg.green_abs_peak_min and n_px >= cfg.green_min_pixels:
            return True
        if n_px >= cfg.green_min_pixels and (peak - green_state['base_peak']) >= cfg.green_jump_min:
            return True
        return False

    percep = RealPerception(eval_green_now)
    pos = LocalMapPosition(cfg)

    def rel_now():
        return node.now() - t0 if t0 is not None else 0.0

    def mark(st, extra=''):
        p = pos.pose()
        report['state_log'].append({'state': st, 't': round(rel_now(), 3), 'pose': [round(p[0], 3), round(p[1], 3), round(math.degrees(p[2]), 1)], 'extra': extra})
        log_fn(f'RACE_STATE {st} t={rel_now():.2f}s pose=({p[0]:.3f},{p[1]:.3f},{math.degrees(p[2]):.1f}deg) {extra}')

    def require_start_clear():
        if os.path.exists(cfg.stop_file):
            raise RuntimeError("external_stop_file_before_arm")
        pts = node.get_scan_points_base()
        if pts is None or len(pts) < 20 or node.now() - node.scan_rx > 0.5:
            raise RuntimeError("insufficient valid lidar data before arm")
        if (node.front_clear_x is None or not math.isfinite(node.front_clear_x)
                or node.front_clear_x < cfg.min_front_before_arm_m):
            raise RuntimeError("front corridor unavailable before arm")

    try:
        if os.path.exists(cfg.stop_file):
            raise RuntimeError("external_stop_file_at_entry")
        if not node.verify_hold_disarm(attempts=3, timeout_each=2.5):
            raise RuntimeError('Initial Hold/Disarm not verified')
        ps = node.get_params(['ARMING_SKIPCHK'])
        if not ps or ps.get('ARMING_SKIPCHK') != 0:
            raise RuntimeError(f'ARMING_SKIPCHK unexpected {ps} — refusing to move')

        # local lidar ready
        tl = node.now()
        while node.now() - tl < 8.0 and (node.get_scan_points_base() is None or len(node.get_scan_points_base()) < 20 or (node.now() - node.scan_rx) > 0.5):
            node.spin_for(0.05)
        require_start_clear()
        log_fn(f'FRONT_LIDAR_READY x={node.front_clear_x:.3f} m')

        # camera pre-arm ROI + baseline
        tf = node.now()
        frames = []
        while node.now() - tf < 3.5 and len(frames) < 10:
            node.spin_for(0.1)
            f = node.get_camera_frame()
            if f is not None:
                frames.append(f)
        if len(frames) < 4:
            raise RuntimeError('camera frames unavailable before arm')
        manual_info = None
        if cfg.green_box and len(cfg.green_box) == 4:
            mean_f = np.mean(np.stack([f.astype(np.float32) for f in frames[-5:]], axis=0), axis=0)
            mx0, my0, mx1, my1 = [int(v) for v in cfg.green_box]
            mx0, my0 = max(0, mx0), max(0, my0)
            mx1, my1 = min(mean_f.shape[1], mx1), min(mean_f.shape[0], my1)
            if mx1 > mx0 and my1 > my0:
                ring_crop = mean_f[max(0, my0-9):min(mean_f.shape[0], my1+9), max(0, mx0-9):min(mean_f.shape[1], mx1+9)]
                inner_crop = mean_f[my0:my1, mx0:mx1]
                ring_gray = float(ring_crop.mean()) if ring_crop.size else 999.0
                inner_gray = float(inner_crop.mean()) if inner_crop.size else 999.0
                manual_info = {'mode': 'manual_checked', 'ring_gray': round(ring_gray, 1), 'box': [mx0, my0, mx1, my1]}
            else:
                ring_gray = 999.0
            if ring_gray < 75.0 and manual_info is not None:
                box, info = tuple(int(v) for v in cfg.green_box), manual_info
            else:
                cfg.green_box = ()
                box, info = auto_locate_green_box(frames, cfg)
                info = {'fallback_reason': 'manual_box_bright_surround', 'manual_info': manual_info, 'auto': info}
        else:
            box, info = auto_locate_green_box(frames, cfg)
        if box is None:
            node.save_diag_frame('no_green_box_frame.jpg', frames[-1])
            raise RuntimeError(f'green lens ROI not located: {info}')
        green_state['box'] = box
        gr_peaks = []
        for f in frames[-5:]:
            x0, y0, x1, y1 = box
            gr_peaks.append(float(np.max(green_excess_map(f)[y0:y1, x0:x1])))
        green_state['base_peak'] = float(np.median(gr_peaks))
        report['green_roi_info'] = info
        report['green_box'] = list(box)
        report['green_base_peak'] = round(green_state['base_peak'], 2)
        if hasattr(node, 'save_box_diag'):
            try: node.save_box_diag(frames[-1], box, 'green_box_prearm.jpg')
            except Exception: pass
        log_fn(f'GREEN_ROI_SET box={list(box)} base_peak={green_state["base_peak"]:.2f} mode={info.get("mode")}')

        # gyro bias while standing disarmed
        bias_vals = []
        tb = node.now()
        while node.now() - tb < 1.0:
            node.spin_for(0.02)
            bias_vals.append(node.w_meas)
        w_bias = float(sum(bias_vals) / max(1, len(bias_vals)))

        # prearm wait (Safety can be pressed while disarmed)
        tw = node.now()
        last_wl = -10.0
        st_p = node.prearm()
        while st_p != 'true' and node.now() - tw < cfg.prearm_wait_s:
            if os.path.exists(cfg.stop_file):
                raise RuntimeError('external_stop_file_prearm')
            if node.now() - last_wl >= 2.0:
                last_wl = node.now()
                log_fn(f'WAITING_PREARM_PRESS_SAFETY elapsed={node.now()-tw:.1f}s state={st_p} (disarmed)')
            node.spin_for(0.4)
            st_p = node.prearm()
        if st_p != 'true':
            raise RuntimeError(f'prearm not true after {cfg.prearm_wait_s:.0f}s')
        log_fn('PREARM_TRUE_ARMING_SKIPCHK_0')

        cd_left = cfg.countdown_s
        while cd_left > 0:
            log_fn(f'COUNTDOWN {int(math.ceil(cd_left))}')
            step = min(1.0, cd_left)
            t_step = node.now()
            while node.now() - t_step < step:
                node.spin_for(0.02)
            cd_left -= step
            if os.path.exists(cfg.stop_file):
                raise RuntimeError('external_stop_file_countdown')
            if node.prearm() != 'true':
                raise RuntimeError('prearm lost during countdown')

        ps = node.get_params(['ARMING_SKIPCHK'])
        if not ps or ps.get('ARMING_SKIPCHK') != 0:
            raise RuntimeError('ARMING_SKIPCHK changed — abort')

        require_start_clear()
        if not node.set_mode(15):
            raise RuntimeError('Failed switch to Guided')
        if node.prearm() != 'true':
            raise RuntimeError('prearm not true in Guided')
        require_start_clear()
        if not node.set_arm(True):
            raise RuntimeError('arm_motors(true) returned false')
        ta = node.now()
        while node.now() - ta < 1.5:
            node.spin_for(0.02)
            if node.status and node.status.armed and node.status.mode == 15:
                break
        if not node.status or not node.status.armed or node.status.mode != 15:
            raise RuntimeError('Guided+armed not confirmed after arm')

        node.spin_for(0.2)
        if node.px is None or node.py is None:
            raise RuntimeError('no pose before mission start')
        px_prev, py_prev = float(node.px), float(node.py)

        t0 = node.now()
        mission_t0 = t0
        mark(race.state, 'armed in Guided; course mission started locally')

        psi_int = 0.0
        last_w_stamp = None
        view_stamp = None
        view_loss = None
        edge_level = 0.0
        previous_edge = trim = 0.0
        yel_push_sm = 0.0
        w_chk = 0.0
        stalled_since = None
        last_twist_change = t0
        s_local = y_local = 0.0
        icp_s = icp_y = 0.0
        acc_ekf_s = acc_ekf_y = 0.0
        prev_icp_pts = None
        last_icp_seq = -1
        v_meas_f = 0.0
        integ_v = 0.0
        v_des_cur = 0.0
        prev_iter_t = t0
        state_enter_t = t0
        last_state = race.state
        start_pose_locked = False
        ref_px, ref_py = float(node.px), float(node.py)
        psi_ref = 0.0
        phi0 = None
        phi0_updates = 0
        phi0_frozen = False
        last_cam_vote_ts = None
        prev_wg_small = None
        prev_wg_px = prev_wg_py = prev_wg_yaw = None
        wg_stable_since = None
        wg_anchor_px = wg_anchor_py = wg_anchor_yaw = None
        last_log_t = -10.0
        last_scan_log_t = -10.0
        stop_reason = 'completed'
        cmd_published_count = 0
        ct_max_observed = 0.0

        while True:
            now = node.now()
            if os.path.exists(cfg.stop_file):
                stop_reason = 'external_stop_file'
                break
            dt_loop = max(0.002, min(0.15, now - prev_iter_t))
            prev_iter_t = now
            t_rel = now - t0

            # Heading from EKF quaternion yaw (same ENU frame as pose.position and twist.linear)
            st_w = node.w_stamp
            if st_w is not None and (last_w_stamp is None or st_w > last_w_stamp):
                last_twist_change = now
                if last_w_stamp is not None:
                    dt_w = st_w - last_w_stamp
                    if 0.0 < dt_w < 0.5:
                        psi_int += (node.w_meas - w_bias) * dt_w
                last_w_stamp = st_w
            yaw_l = getattr(node, 'yaw_local', None)
            yaw_raw = float(yaw_l) if yaw_l is not None else psi_int
            if not math.isfinite(yaw_raw):
                stop_reason = "invalid_heading"
                break
            if st_w is None or not math.isfinite(st_w) or now - last_twist_change > 0.6:
                stop_reason = "twist_stale"
                break

            st = node.status
            if not start_pose_locked:
                ref_px, ref_py = float(node.px), float(node.py)
                theta_start = yaw_raw
                s_local = y_local = 0.0
                if race.state != 'WAIT_GREEN':
                    start_pose_locked = True
            else:
                dx_l = float(node.px) - ref_px
                dy_l = float(node.py) - ref_py
                c0, s0 = math.cos(theta_start), math.sin(theta_start)
                s_local = dx_l * c0 + dy_l * s0
                y_local = -dx_l * s0 + dy_l * c0

            psi_map = wrap_pi(yaw_raw - theta_start) if start_pose_locked else 0.0
            phi0 = theta_start
            px_prev, py_prev = float(node.px), float(node.py)
            pos.update(s_local, y_local, psi_map)

            # freshness & safety guards
            if st is None or (now - node.status_rx) > 1.2 or not st.armed or st.mode != 15 or list(st.failsafe):
                stop_reason = f'status_guard armed={st.armed if st else None} mode={st.mode if st else None}'
                break
            if node.px is None or (now - node.pose_rx) > 0.6:
                stop_reason = 'pose_stale'
                break
            an = node.accel_norm
            if an is not None and (an < cfg.imu_low_g or an > cfg.imu_high_g or node.gyro_xy > cfg.gyro_xy_max):
                stop_reason = f'imu_guard accel={an:.2f} gyro={node.gyro_xy:.2f}'
                break
            if (now - node.scan_rx) > 0.6:
                stop_reason = 'lidar_stale'
                break

            # update perception scan on new lidar frames with current map pose
            if not hasattr(node, '_last_percep_scan_seq'):
                node._last_percep_scan_seq = -1
            if node.scan_seq != node._last_percep_scan_seq:
                pts = node.get_scan_points_base()
                if pts is None or len(pts) < 20:
                    stop_reason = "lidar_invalid"
                    break
                percep.scan(np.asarray(pts, dtype=float), pos.pose())
                node._last_percep_scan_seq = node.scan_seq

            # camera perception while WAIT_GREEN: only vote green when scene & pose are stable (anti-carry)
            scene_stable_now = True
            if race.state != 'WAIT_GREEN':
                wg_stable_since = None
            if race.state == 'WAIT_GREEN':
                f = node.get_camera_frame()
                cts = node.get_camera_ts()
                fresh = f is not None and cts is not None and 0 <= node.now()-cts < 0.35
                new_vote = fresh and (last_cam_vote_ts is None or cts > last_cam_vote_ts)
                if not fresh or (new_vote and last_cam_vote_ts is not None and cts-last_cam_vote_ts >= 0.35):
                    wg_stable_since = None
                    percep.signal.vote(False)
                    percep.scene.green = False
                if new_vote:
                    last_cam_vote_ts = cts
                    small = cv2.cvtColor(cv2.resize(f, (80, 60), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY).astype(np.float32)
                    cur_px, cur_py = float(node.px), float(node.py)
                    cur_yaw = yaw_raw
                    moved = False
                    if prev_wg_small is not None:
                        cdiff = float(np.mean(np.abs(small - prev_wg_small)))
                        dp = math.hypot(cur_px - float(prev_wg_px), cur_py - float(prev_wg_py)) if prev_wg_px is not None else 0.0
                        dyaw = abs(wrap_pi(cur_yaw - float(prev_wg_yaw))) if prev_wg_yaw is not None else 0.0
                        if cdiff > cfg.wg_cam_diff_max or dp > 0.035 or dyaw > 0.07:
                            moved = True
                    # also cumulative drift from anchor while standing
                    if wg_anchor_px is not None:
                        if math.hypot(cur_px - wg_anchor_px, cur_py - wg_anchor_py) > 0.06 or abs(wrap_pi(cur_yaw - wg_anchor_yaw)) > 0.10:
                            moved = True
                    prev_wg_small, prev_wg_px, prev_wg_py, prev_wg_yaw = small, cur_px, cur_py, cur_yaw
                    if moved:
                        if wg_stable_since is not None and now - wg_stable_since > 0.4:
                            log_fn(f'WAIT_GREEN_MOTION_RESET t={rel_now():.2f}s (scene or pose changed — votes reset)')
                        wg_stable_since = None
                        wg_anchor_px, wg_anchor_py, wg_anchor_yaw = cur_px, cur_py, cur_yaw
                        percep.signal.vote(False)
                        percep.scene.green = False
                    else:
                        if wg_stable_since is None:
                            wg_stable_since = now
                            if wg_anchor_px is None:
                                wg_anchor_px, wg_anchor_py, wg_anchor_yaw = cur_px, cur_py, cur_yaw
                scene_stable_now = wg_stable_since is not None and (now - wg_stable_since) >= cfg.wait_green_stable_s
                if scene_stable_now and new_vote:
                    percep.camera(f)

            if not start_pose_locked and os.path.exists(cfg.stop_file):
                stop_reason = 'external_stop_file'
                break
            # Map bounds and cross-track guards (prevent leaving track like track_full_run1).
            if start_pose_locked:
                if not (cfg.map_x_bounds[0] <= pos.x <= cfg.map_x_bounds[1] and cfg.map_y_bounds[0] <= pos.y <= cfg.map_y_bounds[1]):
                    stop_reason = f'map_bounds_guard({pos.x:.2f},{pos.y:.2f})'
                    break
                if race.path is not None and race.state not in ('TURN_IN', 'TURN_OUT', 'DONE') and (now - state_enter_t) > 0.8 and not (ba_backup_active or ba_pivot_active or ba_hold_active):
                    ct = polyline_min_dist(race.path.xy, pos.x, pos.y)
                    if ct > ct_max_observed:
                        ct_max_observed = ct
                    ct_limit = cfg.max_cross_track_m
                    if race.state == 'BUMPS_ZIGZAG':
                        ct_limit = min(ct_limit, 0.14)
                    elif race.state == 'ROADWORKS':
                        ct_limit = min(ct_limit, 0.26)
                    if race.state == 'ROADWORKS' and pos.y < 1.05:
                        ct_limit = max(ct_limit, 0.40)
                    if ct > ct_limit:
                        stop_reason = f'cross_track_guard({ct:.2f}m>{ct_limit:.2f}m)'
                        break

            v_abs = float(node.v_real)
            w_now_f = float(getattr(node, '_w_for_hold', 0.0))
            w_now_f = (0.85 * w_now_f) + (0.15 * abs(float(node.w_meas) - w_bias))
            node._w_for_hold = w_now_f
            v_abs_f = (0.80 * float(getattr(node, '_v_for_hold', 0.0))) + (0.20 * v_abs)
            node._v_for_hold = v_abs_f
            velocity_pair = (v_abs_f, w_now_f)
            sc = percep.scene
            gate_ok = sc.gate_open and ((now - state_enter_t) >= cfg.gate_min_hold_s)
            ba = block_avoider.step(pos.x, pos.y, pos.yaw, node.get_scan_points_base(), race.state, now)
            use_ba = bool(race.state == 'ROADWORKS' and ba.get('active') and ba.get('plan_ok'))
            ba_backup_active = bool(use_ba and ba.get('backup'))
            ba_pivot_active = bool(use_ba and ba.get('pivot'))
            ba_hold_active = bool(use_ba and ba.get('hold'))
            if use_ba and not (ba_backup_active or ba_pivot_active or ba_hold_active) and ba['path_xy']:
                if ba['replace_path'] or race.path is None:
                    try:
                        race.path = course.Path(ba['path_xy'])
                    except ValueError:
                        pass
            scene_for_race = SimpleNamespace(
                green=(sc.green and scene_stable_now) if race.state == 'WAIT_GREEN' else sc.green,
                first=(sc.first or ba['first_side']), free=sc.free, gate_open=gate_ok,
                front_blocked=sc.front_blocked, rear_blocked=sc.rear_blocked,
            )
            pose_r = (pos.x - cfg.sprint_advance_m, pos.y, pos.yaw) if race.state == 'SPRINT' else pos.pose()
            cmd_race = race.step(now, pose_r, velocity_pair, scene_for_race)

            # per-state timeout safety (do not let robot sit forever on track)
            if race.state != last_state:
                if race.state == 'TO_GATE' and race.path is not None:
                    try:
                        pts = [(float(px), float(py)) for px, py in race.path.xy]
                        pts[-1] = (course.GATE_STOP[0] + cfg.gate_stop_shift_m, course.GATE_STOP[1])
                        race.path = course.Path(pts)
                    except Exception:
                        pass
                mark(race.state, f'from {last_state}, first={percep.scene.first} free={percep.scene.free} gate={percep.scene.gate_open}')
                last_state = race.state
                state_enter_t = now
                integ_v = 0.0
                v_des_cur = 0.0

            state_age = now - state_enter_t
            if race.state == 'WAIT_GREEN' and state_age > cfg.max_wait_green_s:
                stop_reason = 'max_wait_green_timeout'
                break
            if race.state == 'WAIT_GATE' and state_age > cfg.max_wait_gate_s:
                stop_reason = 'max_wait_gate_timeout'
                break
            if race.state not in ('WAIT_GREEN', 'WAIT_GATE', 'DONE', 'TIMEOUT') and state_age > cfg.max_state_s:
                stop_reason = f'state_timeout({race.state},{state_age:.1f}s)'
                break
            if race.state == 'DONE':
                stop_reason = 'course_done_finish_reached'
                # hold STOP for 1.4 s to guarantee final stop >=0.5s before disarm
                hold_t = now
                while node.now() - hold_t < 1.4:
                    node.send_twist(0.0, 0.0)
                    node.spin_for(0.02)
                node.hard_stop()
                node.spin_for(0.2)
                break
            if race.state == 'TIMEOUT':
                stop_reason = 'race_lap_timeout_240s'
                break

            if (now - mission_t0) > cfg.max_drive_s:
                stop_reason = 'global_drive_timeout'
                break

            reason_guard = None
            if ba_backup_active:
                cmd_race = (float(ba['v_des']), float(ba['w_des']))
            elif ba_pivot_active:
                cmd_race = (0.0, float(ba['w_des']))
            elif ba_hold_active:
                cmd_race = (0.0, 0.0)
            if race.state == 'WAIT_GREEN':
                cmd_out = STOP
                reason_guard = 'wait_green'
            elif (cmd_race[0] > 0 and percep.scene.front_blocked) or (cmd_race[0] < 0 and percep.scene.rear_blocked):
                cmd_out = STOP
                reason_guard = 'lidar_obstacle_guard'
                race.interrupt()
            elif race.state == 'SPRINT' and node.front_clear_x is not None and node.front_clear_x < cfg.min_front_sprint_m:
                cmd_out = STOP
                reason_guard = 'sprint_front_guard'
                race.interrupt()
            else:
                cmd_out = cmd_race

            v_des = float(cmd_out[0])
            w_des = float(cmd_out[1])

            if race.state in ('BUMPS_ZIGZAG', 'ROADWORKS'):
                stamp = node.get_camera_ts()
                if stamp is None or not 0 <= node.now()-stamp <= 0.4:
                    stop_reason = 'bend_camera_stale'
                    break
                if stamp != view_stamp:
                    frame = node.get_camera_frame()
                    lost, edge_level = road_view(frame)
                    if race.state == 'BUMPS_ZIGZAG':
                        yp_raw, _, _ = yellow_tape_push(frame)
                        yel_push_sm = 0.70 * yp_raw + 0.30 * yel_push_sm
                    else:
                        yel_push_sm = 0.0
                    edge = (tape_clearance(frame) if not lost and pos.y > 1.30 and race.state == 'BUMPS_ZIGZAG'
                            and v_des > 0 and reason_guard is None else 0.0)
                    interval = stamp-view_stamp if view_stamp is not None else 0.0
                    trim = edge_trim(previous_edge, edge, interval, race.state, v_des > 0)
                    previous_edge, view_stamp = edge, stamp
                    if lost and view_loss is None:
                        view_loss = now
                        log_fn(f'ROAD_LOST t={t_rel:.2f} state={race.state}')
                    elif not lost:
                        view_loss = None
                if view_loss is not None and race.state != 'ROADWORKS':
                    v_des = w_des = 0.0
                    reason_guard = 'road_view_lost'
                    if now - view_loss >= 0.20:
                        stop_reason = 'road_view_lost'
                        break
                elif v_des > 0.0:
                    turn = min(1.0, max(0.0, (abs(w_des)-0.25)/0.65))
                    level = max(turn, edge_level)
                    # Preserve planned curvature while reducing ground speed.
                    limited = min(v_des, 0.24 - 0.13*level)
                    w_des *= limited/v_des
                    v_des = limited
                    if race.state == 'BUMPS_ZIGZAG' and reason_guard is None and node.now()-stamp <= 0.20:
                        # Keep the planned turn sign when the map calls for a turn.
                        if w_des * trim < 0:
                            w_des += math.copysign(min(abs(trim),abs(w_des)),trim)
                        else:
                            w_des = max(-1.06,min(1.06,w_des+trim))
            else:
                view_loss = view_stamp = None
                previous_edge = trim = 0.0
                yel_push_sm = 0.0

            # Predictive braking envelope on SPRINT (real Guided cmd=0 decel ~0.3 m/s2 < Path 0.34 m/s2).
            # Envelope reaches 0 at remaining=0.009 where race.py itself transitions to BRAKE_HOLD;
            # v_creep_min keeps last cm above static-friction stall until race transitions itself.
            if race.state == 'SPRINT' and reason_guard is None and v_des > 0.0 and race.path is not None:
                remaining = max(0.0, race.path.s[-1] - race.path.progress)
                v_allow = math.sqrt(max(0.0, 2.0 * cfg.sprint_brake_a * max(0.0, remaining - 0.009)))
                v_des = min(v_des, v_allow)
            if reason_guard is None and cmd_race[0] > 0.0 and 0.0 < v_des < cfg.v_creep_min:
                v_des = cfg.v_creep_min
            if (race.state == 'BUMPS_ZIGZAG' and reason_guard is None
                    and pos.y > 1.05 and yel_push_sm > 0.03):
                push = min(0.35, yel_push_sm)
                if w_des > 0.0 or cmd_out[1] > 0.0:
                    push = min(push, 0.5 * max(0.0, w_des))
                w_des -= push
                w_des = max(-0.6, min(1.15, w_des))

            # Signed body forward ground speed: project EKF local velocity (lx,ly) on current EKF yaw heading.
            vx_l = float(getattr(node, 'vx_l', 0.0))
            vy_l = float(getattr(node, 'vy_l', 0.0))
            h_now = yaw_raw
            v_signed_raw = vx_l * math.cos(h_now) + vy_l * math.sin(h_now)
            on_bend = race.state in ('BUMPS_ZIGZAG', 'ROADWORKS')
            w_chk = 0.60 * w_chk + 0.40 * (float(node.w_meas) - w_bias)
            if on_bend:
                fault = bend_fault(v_signed_raw, w_chk, v_des, w_des)
                if fault:
                    stop_reason = fault
                    node.send_twist(0.0, 0.0)
                    break
            v_meas_f = v_signed_raw if t_rel < 0.15 else (0.60 * v_meas_f + 0.40 * v_signed_raw)

            if race.state == 'BUMPS_ZIGZAG' and v_des >= 0.10 and v_signed_raw < 0.025 and reason_guard is None:
                if stalled_since is None:
                    stalled_since = now
                elif now - stalled_since >= 1.2:
                    stop_reason = "bend_stalled"
                    node.send_twist(0.0, 0.0)
                    break
            else:
                stalled_since = None

            if v_des == 0.0 or reason_guard is not None:
                v_cmd = 0.0
                v_des_cur = 0.0
                integ_v = 0.0
            else:
                delta = v_des - v_des_cur
                rate_lim = cfg.accel_ramp if abs(v_des) > abs(v_des_cur) else cfg.decel_ramp
                max_dv = rate_lim * dt_loop
                v_des_cur += max(-max_dv, min(max_dv, delta))
                if on_bend and v_meas_f >= -0.01:
                    integ_v = release_drag(integ_v, v_des_cur, max(0.0, v_meas_f), dt_loop)
                # A negative EKF sample must not boost forward effort.
                forward_bend = on_bend and v_des > 0
                err_v = v_des_cur - (max(0.0, v_meas_f) if forward_bend else v_meas_f)
                u = cfg.k_vff * v_des_cur + cfg.kp_v * err_v + integ_v
                lim_hi = cfg.v_cmd_fwd_max if v_des > 0 else cfg.v_cmd_rev_max
                lim_lo = -cfg.v_cmd_rev_max if v_des < 0 else 0.0
                if on_bend and v_des > 0:
                    # Do not keep integrating forward throttle while steering lags.
                    lim_hi = min(lim_hi, 3.8 * v_des_cur + 0.08)
                v_cmd = max(lim_lo, min(lim_hi, u))
                if (lim_lo < v_cmd < lim_hi and abs(err_v) < 0.12
                        and not (forward_bend and min(v_signed_raw, v_meas_f) < 0.0)):
                    integ_v = max(-cfg.integ_max, min(cfg.integ_max, integ_v + cfg.ki_v * err_v * dt_loop))
                elif err_v * v_cmd < 0.0:
                    # unwind integrator if sign of command disagrees with needed direction
                    integ_v *= 0.95

            w_meas_z = float(node.w_meas) - w_bias
            if reason_guard is not None or (v_des == 0.0 and race.state not in ('TURN_IN', 'TURN_OUT') and not ba_pivot_active):
                w_cmd = 0.0
            elif race.state == 'SPRINT' and reason_guard is None:
                y_err = pos.y - (course.START[1] + cfg.start_y0)
                w_cmd = -(cfg.sprint_k_y * y_err + cfg.sprint_k_psi * pos.yaw) - cfg.sprint_k_wd * w_meas_z
                w_cmd = max(-cfg.sprint_w_max, min(cfg.sprint_w_max, w_cmd))
            else:
                w_cmd = cfg.w_ff * w_des + cfg.w_fb * (w_des - w_meas_z)
                w_lim = cfg.w_max_turn if race.state in ('TURN_IN', 'TURN_OUT') else (cfg.w_max_reverse if v_des < 0 else cfg.w_max_drive)
                w_cmd = max(-w_lim, min(w_lim, w_cmd))
                if race.state in ('TURN_IN', 'TURN_OUT') and abs(w_des) > 1e-3 and reason_guard is None:
                    if abs(w_cmd) < cfg.w_turn_min_cmd:
                        w_cmd = math.copysign(cfg.w_turn_min_cmd, w_des)
                if v_des == 0.0 and race.state not in ('TURN_IN', 'TURN_OUT'):
                    w_cmd = 0.0 if abs(w_des) < 0.05 else max(-0.3, min(0.3, w_cmd))

            # Smooth v_cmd slew (protect direction relays from abrupt throttle jumps)
            if not hasattr(node, '_v_cmd_prev_out') or reason_guard is not None or v_des == 0.0:
                node._v_cmd_prev_out = 0.0
            max_step_v = cfg.v_cmd_slew_rate * dt_loop
            dv_out = v_cmd - node._v_cmd_prev_out
            if dv_out > max_step_v:
                v_cmd = node._v_cmd_prev_out + max_step_v
            elif dv_out < -max_step_v:
                v_cmd = node._v_cmd_prev_out - max_step_v
            node._v_cmd_prev_out = v_cmd

            samples.append({
                't': t_rel, 'x': pos.x, 'y': pos.y, 'yaw': pos.yaw, 'v': v_signed_raw, 'w': node.w_meas,
                'cmd_v': v_cmd, 'cmd_w': w_cmd, 'v_des': v_des, 'w_des': w_des,
                'state': race.state, 'reason': reason_guard or '', 'fx': node.front_clear_x if node.front_clear_x is not None else -1.0,
            })
            node.send_twist(v_cmd, w_cmd)
            cmd_published_count += 1

            if t_rel - last_log_t >= 1.0:
                last_log_t = t_rel
                log_fn(f'{race.state} t={t_rel:5.1f}s pos=({pos.x:.2f},{pos.y:.2f},{math.degrees(pos.yaw):+.0f}deg) v={v_signed_raw:.2f} vd={v_des:.2f} vc={v_cmd:.2f} wd={w_des:+.2f} wc={w_cmd:+.2f} trim={trim:+.3f} iv={integ_v:+.3f} fx={(node.front_clear_x if node.front_clear_x is not None else -1):.2f} green={percep.scene.green} first={percep.scene.first} free={percep.scene.free} gate={percep.scene.gate_open} r={reason_guard or "-"}')

            node.drain()
            node.spin_for(0.012)

        # if loop broke without hard_stop yet (not DONE branch), ensure clean stop sequence
        tb = node.now()
        while node.now() - tb < 0.25:
            node.send_twist(0.0, 0.0)
            node.spin_for(0.02)
        node.hard_stop()
        node.spin_for(0.25)
        report['hold_disarm_verified'] = node.verify_hold_disarm(attempts=3, timeout_each=2.0)
        report['stop_reason'] = stop_reason
        report['final_race_state'] = race.state
        report['drive_wall_time_s'] = round(rel_now(), 3)
        report['final_pose'] = [round(v, 4) for v in pos.pose()]
        report['cmd_count'] = cmd_published_count
        log_fn('FULL_RACE_RESULT ' + json.dumps({
            k: report[k] for k in ('stop_reason', 'final_race_state', 'drive_wall_time_s', 'final_pose', 'hold_disarm_verified')
        }, ensure_ascii=False))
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
        report['final_race_state'] = race.state
        return report, samples
    finally:
        try:
            report['phi0_rad'] = None if 'theta_start' not in locals() else round(theta_start, 4)
            report['max_cross_track_observed'] = round(locals().get('ct_max_observed', 0.0), 4)
        except Exception:
            pass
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
