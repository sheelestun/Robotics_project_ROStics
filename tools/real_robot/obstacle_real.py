#!/usr/bin/env python3
"""ROS adapter + main for reactive lidar obstacle avoidance on real robocar."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import signal
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch
from geometry_msgs.msg import PoseStamped, TwistStamped
from sensor_msgs.msg import Imu, LaserScan
from rcl_interfaces.srv import GetParameters
from std_srvs.srv import Trigger

sys.path.insert(0, str(Path(__file__).resolve().parent))
import obstacle_core as oc


class Runner(Node):
    def __init__(self):
        super().__init__('obstacle_avoid_runner')
        q = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                       history=HistoryPolicy.KEEP_LAST, depth=1)
        self._pub = self.create_publisher(TwistStamped, '/ap/cmd_vel', q)
        self.mode_cli = self.create_client(ModeSwitch, '/ap/mode_switch')
        self.arm_cli = self.create_client(ArmMotors, '/ap/arm_motors')
        self.pre_cli = self.create_client(Trigger, '/ap/prearm_check')
        self.gp_cli = self.create_client(GetParameters, '/ap/get_parameters')
        self.status = None
        self.status_rx = 0.0
        self.px = None
        self.py = None
        self.pose_rx = 0.0
        self.w_meas = 0.0
        self.w_stamp = None
        self.v_real = 0.0
        self.accel_norm = 9.81
        self.gyro_xy = 0.0
        self.scan_rx = 0.0
        self.scan_count = 0
        self._scan_pts_base = np.zeros((0, 2))
        self._scan_hist_ranges = []
        self._last_scan_meta = None
        self.cam_recorder = None
        self.create_subscription(Status, '/ap/status', self.on_status, q)
        self.create_subscription(PoseStamped, '/ap/pose/filtered', self.on_pose, q)
        self.create_subscription(TwistStamped, '/ap/twist/filtered', self.on_twist, q)
        self.create_subscription(Imu, '/ap/imu/experimental/data', self.on_imu, q)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        assert len(self._subscriptions) == 5, f'subscriptions lost: {len(self._subscriptions)}'

    def get_cam_guard(self):
        return self.cam_recorder.get_guard() if self.cam_recorder is not None else None

    def now(self):
        return time.monotonic()

    def on_status(self, m):
        self.status = m
        self.status_rx = time.monotonic()

    def on_pose(self, m):
        self.px = float(m.pose.position.x)
        self.py = float(m.pose.position.y)
        self.pose_rx = time.monotonic()

    def on_twist(self, m):
        self.w_meas = float(m.twist.angular.z)
        self.w_stamp = float(m.header.stamp.sec) + float(m.header.stamp.nanosec) * 1e-9
        self.v_real = math.hypot(float(m.twist.linear.x), float(m.twist.linear.y))

    def on_imu(self, m):
        ax, ay, az = m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z
        self.accel_norm = math.sqrt(ax * ax + ay * ay + az * az)
        self.gyro_xy = abs(float(m.angular_velocity.x)) + abs(float(m.angular_velocity.y))

    def on_scan(self, m):
        self.scan_count += 1
        self.scan_rx = time.monotonic()
        pts = oc.scan_to_base(m.ranges, m.angle_min, m.angle_increment, m.range_min, m.range_max)
        self._scan_pts_base = pts
        self._scan_hist_ranges.append((m.angle_min, m.angle_increment, m.range_min, m.range_max, list(m.ranges)))
        if len(self._scan_hist_ranges) > 12:
            self._scan_hist_ranges.pop(0)

    def median_scan_cloud(self, n=10):
        if not self._scan_hist_ranges:
            return np.zeros((0, 2))
        chunk = self._scan_hist_ranges[-n:]
        amin, ainc, rmin, rmax = chunk[-1][:4]
        arr = np.array([c[4] for c in chunk if len(c[4]) == len(chunk[-1][4])], dtype=float)
        if arr.shape[0] < 3:
            return self._scan_pts_base.copy()
        med = np.nanmedian(arr, axis=0)
        return oc.scan_to_base(med, amin, ainc, rmin, rmax)

    def get_scan_points_base(self):
        return self._scan_pts_base

    def get_front_corridor_min_x(self, half_w, x_max):
        pts = self._scan_pts_base
        if pts is None or len(pts) == 0:
            return None
        sel = (np.abs(pts[:, 1]) < half_w) & (pts[:, 0] > 0.0) & (pts[:, 0] < x_max)
        return float(np.min(pts[sel, 0])) if np.any(sel) else None

    def drain(self):
        for _ in range(30):
            rclpy.spin_once(self, timeout_sec=0)

    def spin_for(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end and rclpy.ok():
            self.drain()
            rclpy.spin_once(self, timeout_sec=min(0.004, max(0.0, end - time.monotonic())))

    def call(self, cli, req, timeout=3.0):
        f = cli.call_async(req)
        end = time.monotonic() + timeout
        while time.monotonic() < end and rclpy.ok():
            self.drain()
            rclpy.spin_once(self, timeout_sec=0.01)
            if f.done():
                return f.result(), 'ok'
        return None, 'timeout'

    def get_params(self, names):
        req = GetParameters.Request()
        req.names = names[:5]
        r, st = self.call(self.gp_cli, req, 3.0)
        if st != 'ok' or not r or not r.values:
            return None
        return {k: float(v.double_value if v.type == 3 else v.integer_value) for k, v in zip(names[:5], r.values) if v.type in (2, 3)}

    def prearm(self):
        r, st = self.call(self.pre_cli, Trigger.Request(), 2.5)
        return ('true' if r.success else 'false') if (st == 'ok' and r) else 'timeout'

    def set_mode(self, m):
        req = ModeSwitch.Request()
        req.mode = m
        r, st = self.call(self.mode_cli, req, 3.0)
        return bool(st == 'ok' and r and r.status and r.curr_mode == m)

    def set_arm(self, val):
        req = ArmMotors.Request()
        req.arm = bool(val)
        r, st = self.call(self.arm_cli, req, 3.0)
        return bool(st == 'ok' and r and r.result)

    def send_twist(self, v, w):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.twist.linear.x = float(v)
        m.twist.angular.z = float(w)
        self._pub.publish(m)

    def hard_stop(self):
        try:
            req = ModeSwitch.Request()
            req.mode = 4
            self.call(self.mode_cli, req, 1.5)
        except Exception:
            pass
        try:
            areq = ArmMotors.Request()
            areq.arm = False
            self.call(self.arm_cli, areq, 1.5)
        except Exception:
            pass

    def verify_hold_disarm(self, attempts=3, timeout_each=2.5):
        for _ in range(attempts):
            t0 = time.monotonic()
            self.hard_stop()
            end = time.monotonic() + timeout_each
            while time.monotonic() < end and rclpy.ok():
                self.spin_for(0.04)
                if self.status is not None and self.status_rx >= t0 and not self.status.armed and self.status.mode == 4:
                    return True
        return False


class CameraRecorder:
    def __init__(self, mp4_path, frames_dir, fps=15.0):
        self.mp4_path = str(mp4_path)
        self.frames_dir = Path(frames_dir)
        self.frames_dir.mkdir(parents=True, exist_ok=True)
        self.fps = fps
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._caption = 'init'
        self._guard = {'nose_close': 0, 'nose_wide': 0, 'ts': 0.0}
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def set_caption(self, text):
        with self._lock:
            self._caption = text

    def get_guard(self):
        with self._lock:
            return dict(self._guard)

    @staticmethod
    def compute_guard(f):
        hsv = cv2.cvtColor(f, cv2.COLOR_BGR2HSV)
        v_f = float(np.median(hsv[452:478, 80:560, 2]))
        s_f = float(np.median(hsv[452:478, 80:560, 1]))
        m = ((hsv[:, :, 2] < max(50.0, 0.55 * v_f)) | (hsv[:, :, 1] > max(90.0, s_f + 45.0))).astype(np.uint8)
        m[:255, :] = 0
        m[445:, :] = 0
        m[:, :30] = 0
        m[:, 610:] = 0
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)) > 0
        return {
            'nose_close': int(np.sum(m[280:340, 235:405])),
            'nose_wide': int(np.sum(m[255:340, 180:460])),
            'ts': time.monotonic(),
        }

    def _run(self):
        cap = None
        writer = None
        try:
            cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            if not cap.isOpened():
                print('CAM_RECORDER cannot open /dev/video0', flush=True)
                return
            tw = time.monotonic()
            while time.monotonic() - tw < 0.8 and not self._stop.is_set():
                cap.read()
            t0 = time.monotonic()
            next_save = 0.0
            while not self._stop.is_set():
                ok, f = cap.read()
                if not ok or f is None:
                    time.sleep(0.01)
                    continue
                t_rel = time.monotonic() - t0
                try:
                    g = self.compute_guard(f)
                except Exception:
                    g = None
                with self._lock:
                    txt = self._caption
                    if g is not None:
                        self._guard = g
                cv2.putText(f, f'{t_rel:.2f}s {txt[:75]}', (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
                if writer is None:
                    writer = cv2.VideoWriter(self.mp4_path, cv2.VideoWriter_fourcc(*'mp4v'), self.fps, (f.shape[1], f.shape[0]))
                if writer is not None:
                    writer.write(f)
                if t_rel >= next_save:
                    next_save = t_rel + 1.5
                    cv2.imwrite(str(self.frames_dir / f'f_{t_rel:05.2f}.jpg'), f)
        except Exception as e:
            print(f'CAM_RECORDER error {type(e).__name__}: {e}', flush=True)
        finally:
            if writer is not None:
                try:
                    writer.release()
                except Exception:
                    pass
            if cap is not None:
                try:
                    cap.release()
                except Exception:
                    pass

    def stop(self):
        self._stop.set()
        self.thread.join(timeout=3.0)


def body_poly_pts(s, y, psi):
    c, sn = math.cos(psi), math.sin(psi)
    corners = [(oc.BODY_CX + dx, dy) for dx, dy in ((oc.BODY_A, oc.BODY_B), (oc.BODY_A, -oc.BODY_B), (-oc.BODY_A, -oc.BODY_B), (-oc.BODY_A, oc.BODY_B))]
    out = []
    for lx, ly in corners:
        out.append((s + lx * c - ly * sn, y + lx * sn + ly * c))
    return np.array(out, dtype=np.float32)


def draw_map_png(path_png, cloud_base, obstacles, plan, samples=None, title=''):
    canvas = np.full((960, 980, 3), 255, dtype=np.uint8)
    scale = 210.0  # px per meter (S up, Y left)
    ox, oy = 490.0, 900.0

    def px(s, y):
        return int(round(ox - y * scale)), int(round(oy - s * scale))

    for gm in np.arange(0.0, 4.6, 0.5):
        cv2.line(canvas, px(gm, -1.2), px(gm, 1.2), (238, 238, 238), 1)
        cv2.putText(canvas, f'{gm:.1f}m', (px(gm, 1.2)[0] + 3, px(gm, 1.2)[1] + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (150, 150, 150), 1)

    # home center line Y=0 up to goal
    cv2.line(canvas, px(0, 0), px(plan.get('goal_s', 3.2) if plan else 3.2, 0), (210, 210, 255), 1)

    if cloud_base is not None and len(cloud_base):
        cs = cloud_base
        for xb, yb in cs[::2]:
            p = px(xb, yb)
            if 0 <= p[0] < 980 and 0 <= p[1] < 960:
                canvas[p[1], p[0]] = (140, 140, 140)

    for idx, o in enumerate(obstacles or []):
        # base coords (x_b=s, y_b=y)
        c1 = px(o['s_max'], o['y_max'])
        c2 = px(o['s_min'], o['y_min'])
        cv2.rectangle(canvas, (min(c1[0], c2[0]), min(c1[1], c2[1])), (max(c1[0], c2[0]), max(c1[1], c2[1])), (0, 120, 255), 2)
        tx, ty = px(o['s'], o['y'])
        cv2.circle(canvas, (tx, ty), 3, (0, 90, 220), -1)

    if plan and plan.get('s_grid') is not None:
        sg = plan['s_grid']
        ya = plan['y_arr']
        col = (0, 170, 0) if plan.get('plan_ok') else (0, 0, 220)
        for i in range(len(sg) - 1):
            cv2.line(canvas, px(sg[i], ya[i]), px(sg[i + 1], ya[i + 1]), col, 2)
        for frac in (0.25, 0.5, 0.75, 1.0):
            ii = min(len(sg) - 1, int(frac * (len(sg) - 1)))
            poly = body_poly_pts(sg[ii], ya[ii], math.atan(np.interp(sg[ii], sg, np.gradient(ya, sg))))
            pp = np.array([px(sv, yv) for (sv, yv) in poly], dtype=np.int32)
            cv2.polylines(canvas, [pp], True, (210, 170, 60), 1)

    if samples:
        for i in range(len(samples) - 1):
            cv2.line(canvas, px(samples[i]['s'], samples[i]['y']), px(samples[i + 1]['s'], samples[i + 1]['y']), (220, 40, 20), 2)

    pp0 = np.array([px(sv, yv) for (sv, yv) in body_poly_pts(0, 0, 0)], dtype=np.int32)
    cv2.polylines(canvas, [pp0], True, (20, 20, 20), 2)
    cv2.putText(canvas, title[:115], (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (20, 20, 20), 2)
    cv2.putText(canvas, 'green=initial plan, red/blue=actual path, orange boxes=lidar candidates, grey=scan pts', (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (60, 60, 60), 1)
    cv2.imwrite(str(path_png), canvas)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scan-only', action='store_true')
    ap.add_argument('--goal-s', type=float, default=3.2)
    ap.add_argument('--v-cruise', type=float, default=0.21)
    ap.add_argument('--allow-sides', default='both', choices=['both', 'left_only', 'right_only'])
    ap.add_argument('--out-prefix', default='/home/orangepi/avoid1')
    ap.add_argument('--final-y', type=float, default=0.0)
    ap.add_argument('--detect-y-band', type=float, default=0.40)
    ap.add_argument('--min-accept-gap', type=float, default=None)
    ap.add_argument('--fixed-knots', default='')
    ap.add_argument('--extra-boxes', default='')
    ap.add_argument('--live-clear-stop', type=float, default=None)
    ap.add_argument('--min-fixed-true-clr', type=float, default=0.05)
    ap.add_argument('--min-start-front-clear', type=float, default=None)
    ap.add_argument('--no-cam-guard', action='store_true')
    ap.add_argument('--extra-box-slow', type=float, default=None)
    ap.add_argument('--extra-box-stop', type=float, default=None)
    args = ap.parse_args()

    out_p = Path(args.out_prefix)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    res_json = Path(str(out_p) + '_result.json')
    res_txt = Path(str(out_p) + '_result.txt')
    csv_path = Path(str(out_p) + '_telemetry.csv')
    mp4_path = Path(str(out_p) + '_vis.mp4')
    frames_dir = Path(str(out_p) + '_frames')
    map_initial_png = Path(str(out_p) + '_map_initial.png')
    map_final_png = Path(str(out_p) + '_map_final.png')

    cfg = oc.ObstacleConfig(
        mission_goal_s=args.goal_s,
        v_cruise=args.v_cruise,
        allow_sides=args.allow_sides,
        final_y=args.final_y,
        detect_y_band=args.detect_y_band,
    )
    if args.min_accept_gap is not None:
        cfg.min_accept_gap_m = args.min_accept_gap
    if args.live_clear_stop is not None:
        cfg.live_clear_stop_m = args.live_clear_stop
    if args.min_start_front_clear is not None:
        cfg.min_start_front_clear_m = args.min_start_front_clear
    cfg.min_fixed_true_clr_m = args.min_fixed_true_clr
    cfg.cam_guard_enabled = not args.no_cam_guard
    if args.extra_boxes:
        boxes = []
        for part in args.extra_boxes.split(';'):
            vals = [float(x) for x in part.split(',')]
            if len(vals) == 4:
                boxes.append(tuple(vals))
        cfg.extra_boxes_start = tuple(boxes)
    if args.fixed_knots:
        knots = []
        for part in args.fixed_knots.split(';'):
            vals = [float(x) for x in part.split(',')]
            if len(vals) == 2:
                knots.append((vals[0], vals[1]))
        cfg.use_fixed_reference = True
        cfg.fixed_knots = tuple(knots)
        cfg.mission_goal_s = float(knots[-1][0])
        cfg.final_y = float(knots[-1][1])
        cfg.w_max = 0.85
        cfg.k_lat = 2.4
        cfg.kp_w = 2.0
        cfg.kd_w = 0.45
        cfg.accel_ramp = 0.8
        cfg.front_guard_brake_x = 0.22
        cfg.front_guard_min_x = 0.17
        cfg.extra_box_slow_m = args.extra_box_slow if args.extra_box_slow is not None else 0.05
        cfg.extra_box_stop_m = args.extra_box_stop if args.extra_box_stop is not None else 0.032
        cfg.live_clear_stop_m = args.live_clear_stop if args.live_clear_stop is not None else 0.032
        cfg.max_off_path_m = 0.25
        cfg.stall_window_s = 8.0

    rclpy.init()
    node = Runner()
    cam = None

    def on_sig(signum, frame):
        try:
            node.hard_stop()
            ok = node.verify_hold_disarm(attempts=2, timeout_each=1.5)
        except Exception:
            ok = False
        print(f'SIGNAL_STOP sig={signum} hold_disarm={ok}', flush=True)
        os._exit(6)

    for sg in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sg, on_sig)

    latest_logs = []
    def log_fn(msg):
        print(msg, flush=True)
        latest_logs.append(msg)
        if len(latest_logs) > 40:
            latest_logs.pop(0)
        if cam is not None:
            cam.set_caption(msg)

    try:
        for c in (node.mode_cli, node.arm_cli, node.pre_cli, node.gp_cli):
            c.wait_for_service(timeout_sec=10.0)

        # collect >=12 scans at standstill
        t_scan0 = time.monotonic()
        while node.scan_count < 12 and time.monotonic() - t_scan0 < 8.0:
            node.spin_for(0.1)
        if node.scan_count < 10:
            raise RuntimeError(f'not enough lidar scans ({node.scan_count})')

        cloud = node.median_scan_cloud(n=10)
        obs_base = oc.find_obstacles_in_base(cloud, cfg)
        if cfg.use_fixed_reference:
            s_grid, y_arr, u_arr = oc.build_reference_from_knots(cfg.fixed_knots, cfg.mission_goal_s)
            true_clr = oc.path_true_clearance(s_grid, y_arr, cloud)
            plan_ok = bool(true_clr >= cfg.min_fixed_true_clr_m)
            first_plan = {
                'plan_ok': plan_ok, 's_grid': s_grid, 'y_arr': y_arr, 'u_arr': u_arr,
                'total_u': float(u_arr[-1]), 'goal_s': cfg.mission_goal_s, 'locks': [],
                'expected_min_gap_m': round(true_clr, 4),
                'reason': 'fixed_reference' if plan_ok else f'fixed_true_clr_low({true_clr:.3f}m)',
                'sides_all': [], 'n_obs_visible': len(obs_base),
            }
        else:
            first_plan = oc.make_avoid_plan(0.0, 0.0, 0.0, cloud, cfg, require_initial_ok=True)

        draw_map_png(map_initial_png, cloud, obs_base, first_plan, None,
                     f'INIT plan_ok={first_plan["plan_ok"]} gap={first_plan["expected_min_gap_m"]}m goal={cfg.mission_goal_s}m')
        np.save(str(out_p) + '_cloud.npy', cloud)
        (Path(str(out_p) + '_scan.json')).write_text(json.dumps({
            'n_scan_cloud': int(len(cloud)),
            'obs_base': obs_base,
            'first_plan': oc.plan_to_jsonable(first_plan),
        }, ensure_ascii=False, indent=2), encoding='utf-8')
        print('SCAN_OBSERVATIONS ' + json.dumps(obs_base, ensure_ascii=False), flush=True)
        print(f'FIRST_PLAN plan_ok={first_plan["plan_ok"]} gap={first_plan["expected_min_gap_m"]} sides={first_plan["sides_all"]} reason={first_plan["reason"]}', flush=True)

        if args.scan_only:
            print('SCAN_ONLY_DONE', flush=True)
            return

        goal_clr = float(np.min(oc.box_signed_clearance(cloud, cfg.mission_goal_s, cfg.final_y, 0.0))) if len(cloud) else 10.0
        print(f'GOAL_ZONE_CLEARANCE_M={goal_clr:.3f}', flush=True)
        if goal_clr < 0.15:
            raise RuntimeError(f'goal zone too close to obstacles ({goal_clr:.3f} m < 0.15 m) — refusing')
        cam = CameraRecorder(mp4_path, frames_dir)
        node.cam_recorder = cam
        node.spin_for(0.4)
        rep, samples = oc.run_avoid_mission(node, cfg, first_plan, log_fn=log_fn)
        cam.stop()
        cam = None

        # save map with actual trajectory (in start frame coords s,y) + initial base cloud (note: initial cloud was in start base frame at rest -> matches s,y!)
        draw_map_png(map_final_png, cloud, obs_base, first_plan, samples,
                     f"FINAL stop={rep.get('stop_reason')} s={rep.get('final_s_m')} clr={rep.get('min_live_body_clearance_m')}m")

        res_json.write_text(json.dumps(rep, ensure_ascii=False, indent=2), encoding='utf-8')
        lines = [
            f"stop_reason={rep.get('stop_reason')}",
            f"hold_disarm={rep.get('hold_disarm_verified')} skip_end={rep.get('skip_end')}",
            f"final_s={rep.get('final_s_m')} final_y={rep.get('final_y_m')} final_psi={rep.get('final_psi_deg')}",
            f"s_max_reached={rep.get('s_max_reached_m')} drive_time_s={rep.get('drive_time_s')}",
            f"min_live_body_clearance_m={rep.get('min_live_body_clearance_m')}",
            f"min_extra_box_clearance_m={rep.get('min_extra_box_clearance_m')} cam_max_nc={rep.get('cam_max_nose_close_px')}",
            'notes=' + json.dumps(rep.get('notes'), ensure_ascii=False),
        ]
        res_txt.write_text('\n'.join(lines) + '\n', encoding='utf-8')
        with csv_path.open('w', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            w.writerow(['t', 's', 'y', 'psi', 'v', 'w', 'cmd_v', 'cmd_w', 'u_prog', 'off_path', 'e_head', 'fx_min', 'state', 'cam_nc'])
            for s in samples:
                w.writerow([f"{s['t']:.4f}", f"{s['s']:.5f}", f"{s['y']:.5f}", f"{s['psi']:.5f}",
                            f"{s['v']:.5f}", f"{s['w']:.5f}", f"{s['cmd_v']:.5f}", f"{s['cmd_w']:.5f}",
                            f"{s['u_prog']:.5f}", f"{s['off_path']:.5f}", f"{s['e_head']:.5f}", f"{s['fx_min']:.4f}", s['state'], s.get('cam_nc', 0)])
        print('FINAL_RESULT_SUMMARY ' + '\n'.join(lines), flush=True)
    except Exception as e:
        print('MAIN_ERROR', type(e).__name__, str(e), flush=True)
    finally:
        if cam is not None:
            try:
                cam.stop()
            except Exception:
                pass
        try:
            ok = node.verify_hold_disarm(attempts=3, timeout_each=2.0)
            print(f'FINAL_CLEANUP hold_disarm={ok}', flush=True)
        except Exception as e:
            print(f'FINAL_CLEANUP error {e}', flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
