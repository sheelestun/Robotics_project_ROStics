#!/usr/bin/env python3
"""Measure physical turn direction (camera phase correlation) vs cmd_vel angular.z and twist/IMU gyro."""
import json
import math
import os
from pathlib import Path
import signal
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch
from geometry_msgs.msg import PoseStamped, TwistStamped
from sensor_msgs.msg import Imu
from rcl_interfaces.srv import GetParameters
from std_srvs.srv import Trigger

OUT = Path('/home/orangepi')


class Runner(Node):
    def __init__(self):
        super().__init__('calib_turn_sign')
        q = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST, depth=1)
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
        self.gyro_z_imu = 0.0
        self.accel_norm = 9.81
        self.create_subscription(Status, '/ap/status', self.on_status, q)
        self.create_subscription(PoseStamped, '/ap/pose/filtered', self.on_pose, q)
        self.create_subscription(TwistStamped, '/ap/twist/filtered', self.on_twist, q)
        self.create_subscription(Imu, '/ap/imu/experimental/data', self.on_imu, q)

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
        self.gyro_z_imu = float(m.angular_velocity.z)
        ax, ay, az = m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z
        self.accel_norm = math.sqrt(ax * ax + ay * ay + az * az)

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


def bg_shift_px(ref_gray_band, band):
    win = cv2.createHanningWindow((ref_gray_band.shape[1], ref_gray_band.shape[0]), cv2.CV_32F)
    (dx, dy), resp = cv2.phaseCorrelate(ref_gray_band.astype(np.float32), band.astype(np.float32), win)
    return float(dx), float(dy), float(resp)


def guard(node):
    st = node.status
    if st is None or (time.monotonic() - node.status_rx) > 1.2 or not st.armed or st.mode != 15 or list(st.failsafe):
        return f'status_guard armed={st.armed if st else None} mode={st.mode if st else None}'
    return None


def main():
    rclpy.init()
    node = Runner()
    cap = None
    result = {'tests': {}}

    def on_sig(s, f):
        node.hard_stop()
        node.verify_hold_disarm(attempts=2, timeout_each=1.5)
        os._exit(6)

    for sg in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sg, on_sig)

    try:
        for c in (node.mode_cli, node.arm_cli, node.pre_cli, node.gp_cli):
            c.wait_for_service(timeout_sec=10.0)
        if not node.verify_hold_disarm():
            raise RuntimeError('initial Hold/Disarm not verified')
        ps = node.get_params(['ARMING_SKIPCHK'])
        if not ps or ps.get('ARMING_SKIPCHK') != 0:
            raise RuntimeError(f'ARMING_SKIPCHK={ps}')

        cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        tw = time.monotonic()
        while time.monotonic() - tw < 1.0:
            cap.read()

        for label, v_cmd, w_cmd in (('pos_w', 0.45, 0.5), ('neg_w', 0.45, -0.5)):
            if not node.verify_hold_disarm():
                raise RuntimeError('Hold/Disarm before ' + label + ' failed')
            tp = time.monotonic()
            while node.prearm() != 'true' and time.monotonic() - tp < 20.0:
                node.spin_for(0.4)
            if node.prearm() != 'true':
                raise RuntimeError('prearm false before ' + label)
            if not node.set_mode(15):
                raise RuntimeError('Guided switch failed')
            if node.prearm() != 'true':
                raise RuntimeError('prearm false in Guided')
            if not node.set_arm(True):
                raise RuntimeError('arm failed')
            ta = time.monotonic()
            while time.monotonic() - ta < 1.5:
                node.spin_for(0.02)
                if node.status and node.status.armed and node.status.mode == 15:
                    break
            if not node.status or not node.status.armed:
                raise RuntimeError('armed not confirmed')

            node.spin_for(0.2)
            ok, f0 = cap.read()
            ref_gray = cv2.cvtColor(f0, cv2.COLOR_BGR2GRAY)[30:150, :]
            cv2.imwrite(str(OUT / f'calib_turn_{label}_start.jpg'), f0)
            x0, y0 = node.px, node.py
            t0 = time.monotonic()
            rows = []
            mid_saved = False
            end_f = f0
            prev_gray = ref_gray
            integ_dx = 0.0
            while time.monotonic() - t0 < 1.25:
                el = time.monotonic() - t0
                node.send_twist(v_cmd, w_cmd)
                ok, f = cap.read()
                node.drain()
                node.spin_for(0.01)
                if not ok:
                    continue
                end_f = f
                gray = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)[30:150, :]
                dx, dy, resp = bg_shift_px(ref_gray, gray)
                dx_step, _, resp_step = bg_shift_px(prev_gray, gray)
                if abs(dx_step) < 120 and resp_step > 0.05:
                    integ_dx += dx_step
                prev_gray = gray
                d = math.hypot(node.px - x0, node.py - y0)
                rows.append((round(el, 3), round(node.w_meas, 4), round(node.gyro_z_imu, 4), round(dx, 2), round(integ_dx, 2), round(d, 4)))
                if el > 0.6 and not mid_saved:
                    mid_saved = True
                    cv2.imwrite(str(OUT / f'calib_turn_{label}_mid.jpg'), f)
                g = guard(node)
                if g:
                    raise RuntimeError(label + ' ' + g)
                if d > 0.45:
                    break

            tb = time.monotonic()
            while time.monotonic() - tb < 0.3:
                node.send_twist(0.0, 0.0)
                node.spin_for(0.02)
            node.hard_stop()
            node.verify_hold_disarm()
            node.spin_for(0.4)
            ok, fend = cap.read()
            end_f = fend if ok else end_f
            cv2.imwrite(str(OUT / f'calib_turn_{label}_end.jpg'), end_f)
            gray_end = cv2.cvtColor(end_f, cv2.COLOR_BGR2GRAY)[30:150, :]
            dx_end, dy_end, resp_end = bg_shift_px(ref_gray, gray_end)
            summary = {
                'v_cmd': v_cmd,
                'w_cmd': w_cmd,
                'final_bg_shift_x_px': round(dx_end, 2),
                'integ_step_bg_shift_x_px': round(integ_dx, 2),
                'final_bg_shift_resp': round(resp_end, 3),
                'last_rows': rows[-5:],
                'max_abs_w_meas': max((abs(r[1]) for r in rows), default=0.0),
                'mean_w_meas_late': round(sum(r[1] for r in rows[len(rows)//2:]) / max(1, len(rows[len(rows)//2:])), 4),
                'mean_gyro_z_imu_late': round(sum(r[2] for r in rows[len(rows)//2:]) / max(1, len(rows[len(rows)//2:])), 4),
            }
            result['tests'][label] = summary
            print('TURN_CAL ' + label + ' ' + json.dumps(summary, ensure_ascii=False), flush=True)
            (OUT / 'calib_turn_result.json').write_text(json.dumps(result, indent=2), encoding='utf-8')

    except Exception as e:
        print('CALIB_ERROR', type(e).__name__, str(e), flush=True)
    finally:
        if cap is not None:
            cap.release()
        ok = node.verify_hold_disarm()
        node.get_params(['ARMING_SKIPCHK'])
        print(f'FINAL_CLEANUP hold_disarm={ok}', flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
