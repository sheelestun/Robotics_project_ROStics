#!/usr/bin/env python3
"""Closed-loop black-pipe lane keeping on real robocar via /ap/cmd_vel (Guided)."""
import json
import math
import os
from pathlib import Path
import signal
import sys
import time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch
from geometry_msgs.msg import PoseStamped, TwistStamped
from sensor_msgs.msg import Imu
from rcl_interfaces.srv import GetParameters
from std_srvs.srv import Trigger

from lane_detector import LaneDetector, draw_diag

OUT_DIR = Path('/home/orangepi')
RES_JSON = OUT_DIR / 'lane_run_result.json'
RES_TXT = OUT_DIR / 'lane_run_result.txt'
CSV_PATH = OUT_DIR / 'lane_run.csv'
MP4_PATH = OUT_DIR / 'lane_run_vis.mp4'
VIS_DIR = OUT_DIR / 'lane_vis'

V_BASE = 0.42
V_LOST = 0.0
KP_LAT = 1.6
KP_ANG = 1.2
KD_GYRO = 0.6
W_MAX = 0.55
DEADBAND_W = 0.06
DEADBAND_ERR = 0.02
LOST_HOLD_SEC = 0.35
LARGE_ERR_THRESH = 0.55
LARGE_ERR_HOLD_SEC = 0.6
DURATION_SEC = 10.0
MAX_DIST_FROM_START = 1.45
MAX_PATH_LEN = 2.2
WAIT_PREARM_SEC = 40.0
COUNTDOWN_SEC = 3.0


class Runner(Node):
    def __init__(self):
        super().__init__('lane_keep_runner')
        qos_fresh = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._cmd_pub = self.create_publisher(TwistStamped, '/ap/cmd_vel', qos_fresh)
        self.mode_cli = self.create_client(ModeSwitch, '/ap/mode_switch')
        self.arm_cli = self.create_client(ArmMotors, '/ap/arm_motors')
        self.pre_cli = self.create_client(Trigger, '/ap/prearm_check')
        self.gp_cli = self.create_client(GetParameters, '/ap/get_parameters')
        self.status = None
        self.status_rx = 0.0
        self.px = None
        self.py = None
        self.pose_rx = 0.0
        self.accel_norm = 9.81
        self.gyro_xy = 0.0
        self.w_meas = 0.0
        self.cmd_log = []

        self.create_subscription(Status, '/ap/status', self.on_status, qos_fresh)
        self.create_subscription(PoseStamped, '/ap/pose/filtered', self.on_pose, qos_fresh)
        self.create_subscription(TwistStamped, '/ap/twist/filtered', self.on_twist, qos_fresh)
        self.create_subscription(Imu, '/ap/imu/experimental/data', self.on_imu, qos_fresh)

    def on_status(self, m):
        self.status = m
        self.status_rx = time.monotonic()

    def on_pose(self, m):
        self.px = float(m.pose.position.x)
        self.py = float(m.pose.position.y)
        self.pose_rx = time.monotonic()

    def on_twist(self, m):
        self.w_meas = float(m.twist.angular.z)

    def on_imu(self, m):
        ax, ay, az = m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z
        self.accel_norm = math.sqrt(ax * ax + ay * ay + az * az)
        self.gyro_xy = abs(float(m.angular_velocity.x)) + abs(float(m.angular_velocity.y))

    def drain(self):
        for _ in range(25):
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
        self._cmd_pub.publish(m)
        self.cmd_log.append((round(time.monotonic(), 4), round(float(v), 4), round(float(w), 4)))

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


report = {'notes': [], 'samples': 0}


def save_rep():
    RES_JSON.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    lines = list(report.get('notes', []))
    if 'summary' in report:
        lines.append('SUMMARY: ' + json.dumps(report['summary'], ensure_ascii=False))
    lines.append(f"cleanup: hold_disarm={report.get('hold_disarm_verified')} skip_end={report.get('skip_end')}")
    RES_TXT.write_text('\n'.join(lines) + '\n', encoding='utf-8')


def guard(node):
    st = node.status
    if st is None or (time.monotonic() - node.status_rx) > 1.0 or not st.armed or st.mode != 15 or list(st.failsafe):
        return f'status_guard armed={st.armed if st else None} mode={st.mode if st else None} fs={list(st.failsafe) if st else None}'
    if node.px is None or (time.monotonic() - node.pose_rx) > 0.6:
        return 'pose_stale'
    an = node.accel_norm
    if an is not None and (an < 4.5 or an > 20.0 or node.gyro_xy > 6.0):
        return f'imu_tilt accel={an:.2f} gyro={node.gyro_xy:.2f}'
    return None


def open_camera():
    cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    if not cap.isOpened():
        raise RuntimeError('cannot open /dev/video0')
    t_w = time.monotonic()
    while time.monotonic() - t_w < 1.0:
        cap.read()
    return cap


def main():
    rclpy.init()
    node = Runner()
    cap = None
    writer = None
    csv_f = None

    def on_sig(signum, frame):
        try:
            node.hard_stop()
            ok = node.verify_hold_disarm(attempts=2, timeout_each=1.5)
        except Exception:
            ok = False
        report['hold_disarm_verified'] = ok
        report['notes'].append(f'SIGNAL_STOP sig={signum}')
        save_rep()
        print(f'SIGNAL_STOP sig={signum} hold_disarm={ok}', flush=True)
        os._exit(6)

    for sg in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sg, on_sig)

    try:
        for c in (node.mode_cli, node.arm_cli, node.pre_cli, node.gp_cli):
            c.wait_for_service(timeout_sec=10.0)
        if not node.verify_hold_disarm(attempts=3, timeout_each=2.5):
            raise RuntimeError('Initial Hold/Disarm not verified')
        ps = node.get_params(['ARMING_SKIPCHK'])
        if not ps or ps.get('ARMING_SKIPCHK') != 0:
            raise RuntimeError(f'ARMING_SKIPCHK unexpected {ps} — refusing')

        cap = open_camera()
        VIS_DIR.mkdir(parents=True, exist_ok=True)
        ld = LaneDetector()

        st_p = node.prearm()
        tw = time.monotonic()
        last_w_note = -10.0
        while st_p != 'true' and time.monotonic() - tw < WAIT_PREARM_SEC and rclpy.ok():
            if time.monotonic() - last_w_note >= 2.0:
                last_w_note = time.monotonic()
                print(f'WAITING_PREARM elapsed={time.monotonic()-tw:.1f}s state={st_p} (press red Safety button once if blocked)', flush=True)
            node.spin_for(0.5)
            st_p = node.prearm()
        if st_p != 'true':
            raise RuntimeError(f'prearm not true after {WAIT_PREARM_SEC:.0f}s (last={st_p})')
        print('PREARM_TRUE with ARMING_SKIPCHK=0', flush=True)

        cd_left = COUNTDOWN_SEC
        while cd_left > 0 and rclpy.ok():
            cnum = int(math.ceil(cd_left))
            print(f'COUNTDOWN {cnum}', flush=True)
            step = min(1.0, cd_left)
            t_step = time.monotonic()
            while time.monotonic() - t_step < step and rclpy.ok():
                ok, f = cap.read()
                if ok and f is not None:
                    d = ld.process(f)
                node.spin_for(0.02)
            cd_left -= step
            if node.prearm() != 'true':
                raise RuntimeError('prearm lost during countdown (Safety pressed again?) — aborting before arm')

        ps = node.get_params(['ARMING_SKIPCHK'])
        if not ps or ps.get('ARMING_SKIPCHK') != 0:
            raise RuntimeError(f'ARMING_SKIPCHK changed {ps} — abort')

        if not node.set_mode(15):
            raise RuntimeError('Failed switch to Guided')
        if node.prearm() != 'true':
            raise RuntimeError('prearm not true in Guided')
        if not node.set_arm(True):
            raise RuntimeError('arm_motors(true) returned false')
        ta = time.monotonic()
        while time.monotonic() - ta < 1.5:
            node.spin_for(0.02)
            if node.status and node.status.armed and node.status.mode == 15:
                break
        if not node.status or not node.status.armed or node.status.mode != 15:
            raise RuntimeError('Guided+armed not confirmed after arm request')
        tp = time.monotonic()
        while time.monotonic() - tp < 1.0:
            node.spin_for(0.03)
            if node.px is not None and node.pose_rx >= ta - 0.2:
                break

        sx0, sy0 = node.px, node.py
        t0 = time.monotonic()
        last_frame_rx = t0
        lost_since = None
        large_err_since = None
        elat_f = None
        eang_f = None
        path_len = 0.0
        prev_xy = (node.px, node.py)
        frames = 0
        valid_near = 0
        valid_both = 0
        stop_reason = 'duration_limit'
        last_log = -1.0
        saved_marks = set()
        last_vis = None
        writer = None
        csv_f = CSV_PATH.open('w', encoding='utf-8')
        csv_f.write('t,reason_near,reason_far,nl,nr,fl,fr,elat,eang,w_meas,v_cmd,w_cmd,d,path_len\n')

        print('LANE_RUN_START', flush=True)
        while rclpy.ok():
            now = time.monotonic()
            el = now - t0
            ok, f = cap.read()
            if ok and f is not None:
                last_frame_rx = time.monotonic()
            else:
                f = None

            node.drain()
            node.spin_for(0.004)

            g = guard(node)
            if g:
                stop_reason = 'guard_' + g
                break
            if time.monotonic() - last_frame_rx > 0.35:
                stop_reason = 'camera_stale'
                break
            if el >= DURATION_SEC:
                stop_reason = 'duration_limit'
                break

            if f is None:
                continue
            frames += 1
            det = ld.process(f)
            near_ok = det['near']['center'] is not None
            if near_ok:
                valid_near += 1
            if det['both_ok']:
                valid_both += 1

            if near_ok:
                lost_since = None
                elat = det['e_lat']
                eang = det['e_ang'] if det['e_ang'] is not None else 0.0
                elat_f = elat if elat_f is None else (0.55 * elat_f + 0.45 * elat)
                eang_f = eang if eang_f is None else (0.55 * eang_f + 0.45 * eang)
                w_cmd = KP_LAT * elat_f + KP_ANG * eang_f + KD_GYRO * node.w_meas
                if abs(elat_f) < DEADBAND_ERR and abs(w_cmd) < DEADBAND_W:
                    w_cmd = 0.0
                w_cmd = max(-W_MAX, min(W_MAX, w_cmd))
                v_cmd = V_BASE
                if abs(elat_f) > LARGE_ERR_THRESH:
                    if large_err_since is None:
                        large_err_since = now
                    elif now - large_err_since > LARGE_ERR_HOLD_SEC:
                        stop_reason = f'large_lane_error({elat_f:+.2f})'
                        node.send_twist(0.0, 0.0)
                        break
                else:
                    large_err_since = None
            else:
                if lost_since is None:
                    lost_since = now
                lost_for = now - lost_since
                v_cmd = V_LOST
                w_cmd = 0.0
                if lost_for >= LOST_HOLD_SEC:
                    stop_reason = f"lost_lane({det['near']['reason']})"
                    node.send_twist(0.0, 0.0)
                    break

            node.send_twist(v_cmd, w_cmd)

            d = math.hypot(node.px - sx0, node.py - sy0)
            step_d = math.hypot(node.px - prev_xy[0], node.py - prev_xy[1])
            if step_d < 0.2:
                path_len += step_d
            prev_xy = (node.px, node.py)

            if d > MAX_DIST_FROM_START:
                stop_reason = 'distance_cap'
                break
            if path_len > MAX_PATH_LEN:
                stop_reason = 'path_cap'
                break

            def s_or_empty(v):
                return '' if v is None else str(v)
            csv_f.write(
                f"{el:.3f},{det['near']['reason']},{det['far']['reason']},"
                f"{s_or_empty(det['near']['left'])},{s_or_empty(det['near']['right'])},{s_or_empty(det['far']['left'])},{s_or_empty(det['far']['right'])},"
                f"{det['e_lat'] if det['e_lat'] is not None else ''},"
                f"{det['e_ang'] if det['e_ang'] is not None else ''},"
                f"{node.w_meas:.4f},{v_cmd:.3f},{w_cmd:.3f},{d:.4f},{path_len:.4f}\n"
            )

            vis = draw_diag(f, det, f'v={v_cmd:.2f} w={w_cmd:+.2f} t={el:.1f}s')
            last_vis = vis
            if writer is None:
                writer = cv2.VideoWriter(str(MP4_PATH), cv2.VideoWriter_fourcc(*'mp4v'), 15.0, (vis.shape[1], vis.shape[0]))
            writer.write(vis)

            for tag, tmark in (('f0_start', 0.0), ('f1_early', 1.5), ('f2_mid', 4.5), ('f3_late', 8.0)):
                if el >= tmark and tag not in saved_marks:
                    saved_marks.add(tag)
                    cv2.imwrite(str(VIS_DIR / f'{tag}.jpg'), vis)

            if el - last_log >= 0.4:
                last_log = el
                el_s = f'{elat_f:+.3f}' if elat_f is not None else 'NA'
                print(f"LANE t={el:4.2f}s near={det['near']['reason']} elat={el_s} v={v_cmd:.2f} w={w_cmd:+.3f} w_meas={node.w_meas:+.3f} d={d:.3f} path={path_len:.3f}", flush=True)

        tb = time.monotonic()
        while time.monotonic() - tb < 0.35 and rclpy.ok():
            node.send_twist(0.0, 0.0)
            node.spin_for(0.02)
        node.hard_stop()
        node.spin_for(0.3)
        ok_hd = node.verify_hold_disarm(attempts=3, timeout_each=2.0)
        report['hold_disarm_verified'] = ok_hd
        if writer is not None:
            writer.release()
            writer = None
        if csv_f is not None:
            csv_f.close()
            csv_f = None
        if cap is not None:
            cap.release()
            cap = None

        if last_vis is not None:
            cv2.imwrite(str(VIS_DIR / 'f4_final.jpg'), last_vis)
        report['summary'] = {
            'stop_reason': stop_reason,
            'drive_wall_time_s': round(time.monotonic() - t0, 3),
            'frames': frames,
            'near_valid_pct': round(100.0 * valid_near / max(1, frames), 1),
            'both_valid_pct': round(100.0 * valid_both / max(1, frames), 1),
            'dist_from_start_m': round(math.hypot(node.px - sx0, node.py - sy0), 4) if node.px is not None else None,
            'path_len_m': round(path_len, 4),
            'last_pos': [round(node.px, 4), round(node.py, 4)] if node.px is not None else None,
            'start_pos': [round(sx0, 4), round(sy0, 4)] if sx0 is not None else None,
        }
        save_rep()
        print('LANE_RUN_RESULT ' + json.dumps(report['summary'], ensure_ascii=False), flush=True)

    except Exception as e:
        report['notes'].append(f'Error: {type(e).__name__}: {e}')
        print('ERROR_OCCURRED', type(e).__name__, str(e), flush=True)
        save_rep()
    finally:
        try:
            if cap is not None:
                cap.release()
        except Exception:
            pass
        try:
            if writer is not None:
                writer.release()
        except Exception:
            pass
        try:
            if csv_f is not None:
                csv_f.close()
        except Exception:
            pass
        if not report.get('hold_disarm_verified'):
            report['hold_disarm_verified'] = node.verify_hold_disarm(attempts=3, timeout_each=2.0)
        ps = node.get_params(['ARMING_SKIPCHK'])
        report['skip_end'] = ps['ARMING_SKIPCHK'] if ps and 'ARMING_SKIPCHK' in ps else None
        save_rep()
        print(f"FINAL_CLEANUP hold_disarm={report['hold_disarm_verified']} skip_end={report['skip_end']}", flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
