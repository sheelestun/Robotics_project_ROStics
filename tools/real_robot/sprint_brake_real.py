#!/usr/bin/env python3
"""ROS adapter + main entry for real robocar station-2 (sprint & brake) test."""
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
import urllib.request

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
from sprint_brake_core import SprintConfig, run_mission


class Runner(Node):
    def __init__(self):
        super().__init__('sprint_brake_runner')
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
        self.front_clear_x = None
        self.scan_rx = 0.0
        self.light_monitor = None
        self.light_url = 'http://192.168.1.95:18765'

        self.create_subscription(Status, '/ap/status', self.on_status, q)
        self.create_subscription(PoseStamped, '/ap/pose/filtered', self.on_pose, q)
        self.create_subscription(TwistStamped, '/ap/twist/filtered', self.on_twist, q)
        self.create_subscription(Imu, '/ap/imu/experimental/data', self.on_imu, q)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)

    def now(self):
        return time.monotonic()

    def set_light_monitor(self, m):
        self.light_monitor = m

    def get_light_observation(self):
        return self.light_monitor.get_obs() if self.light_monitor is not None else None

    def calibrate_light_roi(self, timeout_s=30.0):
        mon = self.light_monitor
        if mon is None:
            return None
        if not self.set_light_color('off'):
            return None
        self.spin_for(0.7)
        t_off = time.monotonic()
        self.spin_for(0.7)
        m_off = mon.mean_since(t_off)
        if not self.set_light_color('red'):
            return None
        self.spin_for(0.7)
        t_red = time.monotonic()
        self.spin_for(0.7)
        m_red = mon.mean_since(t_red)
        if m_off is None or m_red is None:
            return None
        return mon.calibrate_pair(m_off, m_red)

    def set_light_color(self, color):
        url = self.light_url.rstrip('/') + '/set?c=' + str(color)
        try:
            with urllib.request.urlopen(url, timeout=2.0) as resp:
                ok = (resp.status == 200)
            self.drain()
            return ok
        except Exception as e:
            print(f'SET_LIGHT_HTTP_ERROR color={color} {type(e).__name__}: {e}', flush=True)
            return False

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
        r = np.array(m.ranges, dtype=float)
        a = m.angle_min + np.arange(len(r)) * m.angle_increment
        valid = np.isfinite(r) & (r >= max(m.range_min, 0.10)) & (r <= min(m.range_max, 15.0))
        # URDF laser_frame: xyz=(-0.13,0,0.1135), rpy=(0,0,pi) relative to base_link
        xb = -0.13 - r[valid] * np.cos(a[valid])
        yb = -r[valid] * np.sin(a[valid])
        sel = (np.abs(yb) < 0.13) & (xb > 0.0)
        self.front_clear_x = float(np.min(xb[sel])) if np.any(sel) else 30.0
        self.scan_rx = time.monotonic()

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
    """Runs in its own daemon thread so MJPG decode + mp4 encode never stalls the control loop."""

    def __init__(self, mp4_path, frames_dir, fps=15.0):
        self.mp4_path = str(mp4_path)
        self.frames_dir = Path(frames_dir)
        self.frames_dir.mkdir(parents=True, exist_ok=True)
        self.fps = fps
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._caption = 'init'
        self._t0 = time.monotonic()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def set_caption(self, text):
        with self._lock:
            self._caption = text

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
            self._t0 = time.monotonic()
            next_save = 0.0
            while not self._stop.is_set():
                ok, f = cap.read()
                if not ok or f is None:
                    time.sleep(0.01)
                    continue
                t_rel = time.monotonic() - self._t0
                with self._lock:
                    txt = self._caption
                cv2.putText(f, f'{t_rel:.2f}s {txt[:75]}', (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (0, 255, 255), 2)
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


class CameraLightMonitor:
    """Camera thread: records video and produces voted light colors via off->red differential ROI calibration."""

    def __init__(self, mp4_path, frames_dir, fps=15.0):
        import collections
        self._deque_cls = collections.deque
        self.mp4_path = str(mp4_path)
        self.frames_dir = Path(frames_dir)
        self.frames_dir.mkdir(parents=True, exist_ok=True)
        self.fps = fps
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._caption = 'init'
        self._roi = None
        self._bg = None
        self._prev_raw = None
        self._votes = 0
        self._stable_color = 'unknown'
        self._obs = {'color': 'unknown', 'raw_color': 'unknown', 'ts': None}
        self._frames = collections.deque(maxlen=80)
        self._last_saved_color = None
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def set_caption(self, text):
        with self._lock:
            self._caption = text

    def get_obs(self):
        with self._lock:
            return dict(self._obs)

    def mean_since(self, ts_mark, n=8):
        with self._lock:
            sel = [f for (t, f) in self._frames if t >= ts_mark]
        if len(sel) < n:
            return None
        arr = [f.astype(np.float32) for f in sel[-n:]]
        return np.mean(np.stack(arr, axis=0), axis=0)

    def _classify_with(self, f, roi, bg):
        x0, y0, x1, y1 = roi
        mm = f[y0:y1, x0:x1].astype(np.float32).mean(axis=(0, 1))  # B,G,R
        dR = float(mm[2] - bg[2])
        dG = float(mm[1] - bg[1])
        if max(abs(dR), abs(dG)) < 15.0:
            lab = 'off'
        elif dR > 25.0 and (dR - dG) > 25.0:
            lab = 'red'
        elif dG > 25.0 and (dG - dR) > 25.0:
            lab = 'green'
        elif dR > 25.0 and dG > 25.0 and abs(dR - dG) <= 25.0:
            lab = 'yellow'
        else:
            lab = 'unknown'
        return lab, dR, dG

    def calibrate_pair(self, m_off, m_red):
        d = m_red - m_off
        dR, dG, dB = d[:, :, 2], d[:, :, 1], d[:, :, 0]
        dRed = dR - 0.5 * (dG + dB)
        w = np.clip(dRed, 0, None)
        wmax = float(w.max()) if w.size else 0.0
        if wmax < 50.0:
            print(f'CALIB_DIFF_WEAK_SIGNAL max_dRed={wmax:.1f} (<50 — экран не виден или перекрыт окном)', flush=True)
            return None
        ys, xs = np.nonzero(w >= 0.55 * wmax)
        wsel = w[ys, xs] ** 2
        cx = float(np.average(xs, weights=wsel))
        cy = float(np.average(ys, weights=wsel))
        side = 44
        fh, fw = m_off.shape[:2]
        rx0 = max(0, min(fw - side, int(round(cx - side / 2))))
        ry0 = max(0, min(fh - side, int(round(cy - side / 2))))
        rx1, ry1 = rx0 + side, ry0 + side
        roi = (int(rx0), int(ry0), int(rx1), int(ry1))
        bg = m_off[ry0:ry1, rx0:rx1].mean(axis=(0, 1))

        with self._lock:
            self._roi = roi
            self._bg = bg
            # classify current newest frame immediately
            latest_f = self._frames[-1][1] if self._frames else m_red
            lab0, dr0, dg0 = self._classify_with(latest_f, roi, bg)
            self._stable_color = 'red' if lab0 == 'red' else lab0
            self._prev_raw = lab0
            self._votes = 3
            self._obs = {'color': self._stable_color, 'raw_color': lab0,
                         'ts': self._frames[-1][0] if self._frames else time.monotonic(),
                         'dR': round(dr0, 1), 'dG': round(dg0, 1)}

        vis = np.clip(m_red, 0, 255).astype(np.uint8).copy()
        cv2.rectangle(vis, (roi[0], roi[1]), (roi[2], roi[3]), (255, 255, 255), 2)
        cv2.imwrite(str(self.frames_dir / 'light_calib_roi.jpg'), vis)
        return {'roi': list(roi), 'center': [round(cx, 1), round(cy, 1)], 'dRed_max': round(wmax, 1)}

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
                print('CAM_LIGHT cannot open /dev/video0', flush=True)
                return
            tw = time.monotonic()
            while time.monotonic() - tw < 0.8 and not self._stop.is_set():
                cap.read()
            t0 = time.monotonic()
            next_save = 0.0
            while not self._stop.is_set():
                ok, f = cap.read()
                ts = time.monotonic()
                if not ok or f is None:
                    time.sleep(0.01)
                    continue
                dR, dG = 0.0, 0.0
                with self._lock:
                    self._frames.append((ts, f))
                    if self._roi is not None and self._bg is not None:
                        raw_lab, dR, dG = self._classify_with(f, self._roi, self._bg)
                        if raw_lab == self._prev_raw:
                            self._votes += 1
                        else:
                            self._prev_raw = raw_lab
                            self._votes = 1
                        if self._votes >= 3:
                            self._stable_color = raw_lab
                        self._obs = {
                            'color': self._stable_color,
                            'raw_color': raw_lab,
                            'ts': ts,
                            'dR': round(dR, 1), 'dG': round(dG, 1),
                        }
                    else:
                        self._obs = {'color': 'unknown', 'raw_color': 'unknown', 'ts': ts}
                    stable_now = self._stable_color
                    roi_now = self._roi
                    caption = self._caption

                vis = f.copy()
                if roi_now is not None:
                    cv2.rectangle(vis, (roi_now[0], roi_now[1]), (roi_now[2], roi_now[3]), (255, 255, 255), 1)
                cv2.putText(vis, f'light={stable_now} dR={dR:.0f} dG={dG:.0f}', (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (255, 255, 255), 2)
                cv2.putText(vis, f'{time.monotonic()-t0:.2f}s {caption[:65]}', (8, 46), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)

                if writer is None:
                    writer = cv2.VideoWriter(self.mp4_path, cv2.VideoWriter_fourcc(*'mp4v'), self.fps, (vis.shape[1], vis.shape[0]))
                if writer is not None:
                    writer.write(vis)

                t_rel = time.monotonic() - t0
                if t_rel >= next_save:
                    next_save = t_rel + 1.5
                    cv2.imwrite(str(self.frames_dir / f'f_{t_rel:05.2f}.jpg'), vis)
                if stable_now != self._last_saved_color and stable_now in ('red', 'yellow', 'green'):
                    self._last_saved_color = stable_now
                    cv2.imwrite(str(self.frames_dir / f'light_{stable_now}.jpg'), vis)
        except Exception as e:
            print(f'CAM_LIGHT error {type(e).__name__}: {e}', flush=True)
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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--mode', choices=['outer_pi', 'raw'], default='outer_pi')
    ap.add_argument('--sprint', type=float, default=0.37)
    ap.add_argument('--no-lidar', action='store_true')
    ap.add_argument('--resume', action='store_true')
    ap.add_argument('--out-prefix', default='/home/orangepi/sprint1')
    ap.add_argument('--brake-a-est', type=float, default=None)
    ap.add_argument('--brake-t-lag', type=float, default=None)
    ap.add_argument('--check-only', action='store_true')
    ap.add_argument('--no-gate', action='store_true')
    ap.add_argument('--kp-v', type=float, default=None)
    ap.add_argument('--ki-v', type=float, default=None)
    ap.add_argument('--light-test', action='store_true')
    ap.add_argument('--light-url', default='http://192.168.1.95:18765')
    ap.add_argument('--red-hold', type=float, default=4.0)
    ap.add_argument('--yellow-hold', type=float, default=2.5)
    ap.add_argument('--min-front-margin', type=float, default=None)
    ap.add_argument('--brake-target', type=float, default=None)
    ap.add_argument('--max-d-cap', type=float, default=None)
    args = ap.parse_args()

    out_p = Path(args.out_prefix)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    res_json = Path(str(out_p) + '_result.json')
    res_txt = Path(str(out_p) + '_result.txt')
    csv_path = Path(str(out_p) + '_telemetry.csv')
    mp4_path = Path(str(out_p) + '_vis.mp4')
    frames_dir = Path(str(out_p) + '_frames')

    cfg = SprintConfig(mode=args.mode, sprint_speed=args.sprint, resume_after=args.resume)
    if args.brake_a_est is not None:
        cfg.brake_a_est = args.brake_a_est
    if args.brake_t_lag is not None:
        cfg.brake_t_lag = args.brake_t_lag
    if args.no_lidar:
        cfg.require_lidar = False
    if args.no_gate:
        cfg.gate_enabled = False
    if args.kp_v is not None:
        cfg.kp_v = args.kp_v
    if args.ki_v is not None:
        cfg.ki_v = args.ki_v
    if args.light_test:
        cfg.light_test = True
        cfg.red_hold_s = args.red_hold
        cfg.yellow_hold_s = args.yellow_hold
        cfg.duration_max_s = 40.0
    if args.min_front_margin is not None:
        cfg.min_front_clear_margin_m = args.min_front_margin
    if args.brake_target is not None:
        bt = args.brake_target
        cfg.brake_target = bt
        cfg.zone_start = bt - 0.16
        cfg.zone_end = bt + 0.20
        cfg.max_brake_attempts = 1
        cfg.max_d_cap = bt + 0.50
    if args.max_d_cap is not None:
        cfg.max_d_cap = args.max_d_cap

    rclpy.init()
    node = Runner()
    cam = None
    latest_summary = {}

    def persist(rep):
        res_json.write_text(json.dumps(rep, ensure_ascii=False, indent=2), encoding='utf-8')
        lines = list(rep.get('notes', []))
        lines.append(f"stop_reason={rep.get('stop_reason')} hold_disarm={rep.get('hold_disarm_verified')} skip_end={rep.get('skip_end')} final_d={rep.get('final_d_m')}")
        if rep.get('station1'):
            lines.append('STATION1: ' + json.dumps(rep['station1'], ensure_ascii=False))
            lines.append(f"total_light_plus_s2_physical={rep.get('total_points_light_plus_station2_physical')}")
        for s in rep.get('state_log', []):
            lines.append('state: ' + json.dumps(s, ensure_ascii=False))
        if rep.get('metrics'):
            lines.append('METRICS: ' + json.dumps(rep['metrics'], ensure_ascii=False))
        res_txt.write_text('\n'.join(lines) + '\n', encoding='utf-8')

    def log_fn(msg):
        print(msg, flush=True)
        if cam is not None:
            cam.set_caption(msg)
        if msg.startswith('STATE ') or 't=' in msg:
            # keep last log snippet for telemetry header info
            pass

    def on_sig(signum, frame):
        if args.light_test:
            try:
                node.set_light_color('off')
            except Exception:
                pass
        try:
            node.hard_stop()
            ok = node.verify_hold_disarm(attempts=2, timeout_each=1.5)
        except Exception:
            ok = False
        rep = {'stop_reason': f'SIGNAL_{signum}', 'hold_disarm_verified': ok, 'metrics': latest_summary or None}
        persist(rep)
        print(f'SIGNAL_STOP sig={signum} hold_disarm={ok}', flush=True)
        os._exit(6)

    for sg in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sg, on_sig)

    try:
        for c in (node.mode_cli, node.arm_cli, node.pre_cli, node.gp_cli):
            c.wait_for_service(timeout_sec=10.0)
        if args.check_only:
            ok_hd = node.verify_hold_disarm(attempts=3, timeout_each=2.5)
            node.spin_for(2.5)
            ps = node.get_params(['ARMING_SKIPCHK'])
            info = {
                'check_only': True,
                'hold_disarm_verified': ok_hd,
                'armed': node.status.armed if node.status else None,
                'mode': node.status.mode if node.status else None,
                'pose': [node.px, node.py],
                'v_real': node.v_real,
                'w_meas': node.w_meas,
                'accel_norm': round(node.accel_norm, 3),
                'front_clear_x': node.front_clear_x,
                'scan_age_s': round(time.monotonic() - node.scan_rx, 3) if node.scan_rx else None,
                'prearm': node.prearm(),
                'ARMING_SKIPCHK': ps.get('ARMING_SKIPCHK') if ps else None,
                'camera_ok': cv2.VideoCapture(0, cv2.CAP_V4L2).isOpened(),
            }
            print('CHECK_ONLY_RESULT ' + json.dumps(info, ensure_ascii=False), flush=True)
            return

        node.light_url = args.light_url
        if args.light_test:
            cam = CameraLightMonitor(mp4_path, frames_dir)
            node.set_light_monitor(cam)
        else:
            cam = CameraRecorder(mp4_path, frames_dir)
        node.spin_for(0.5)

        rep, samples = run_mission(node, cfg, log_fn=log_fn)
        latest_summary = rep.get('metrics') or {}
        if cam is not None:
            cam.stop()
            cam = None
        persist(rep)
        with csv_path.open('w', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            w.writerow(['t', 'x', 'y', 'yaw', 'v', 'w', 'cmd_v', 'cmd_w', 'd', 'v_des', 'state', 'light'])
            for s in samples:
                w.writerow([f"{s['t']:.4f}", f"{s['x']:.5f}", f"{s['y']:.5f}", f"{s['yaw']:.5f}",
                            f"{s['v']:.5f}", f"{s['w']:.5f}", f"{s['cmd_v']:.5f}", f"{s['cmd_w']:.5f}",
                            f"{s['d']:.5f}", f"{s['v_des']:.5f}", s['state'], s.get('light', 'none')])
        print('SPRINT_RESULT ' + json.dumps({
            'stop_reason': rep.get('stop_reason'),
            'hold_disarm_verified': rep.get('hold_disarm_verified'),
            'skip_end': rep.get('skip_end'),
            'final_d_m': rep.get('final_d_m'),
            'final_psi_deg': rep.get('final_psi_deg'),
            'in_zone_when_hold_released': rep.get('in_zone_when_hold_released'),
            'station1': rep.get('station1'),
            'total_light_plus_station2_physical': rep.get('total_points_light_plus_station2_physical'),
            'metrics': rep.get('metrics'),
            'notes': rep.get('notes'),
        }, ensure_ascii=False), flush=True)
    except Exception as e:
        print('MAIN_ERROR', type(e).__name__, str(e), flush=True)
        persist({'stop_reason': 'main_exception', 'notes': [f'{type(e).__name__}: {e}']})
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
