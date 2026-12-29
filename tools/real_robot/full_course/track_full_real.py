#!/usr/bin/env python3
"""ROS 2 Lyrical adapter + CLI for full AutoRace 2026 course on real robocar."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import signal
import sys
import time

import numpy as np
import rclpy

from sprint_brake_real import Runner as BaseRunner
from track_stage1_real import TrackCamera
from track_full_core import FullCourseConfig, run_full_race


class FullRaceRunner(BaseRunner):
    def __init__(self, cam):
        self.cam = cam
        self._scan_pts_base = np.zeros((0, 2), dtype=float)
        self.scan_seq = 0
        self.v_fwd = 0.0
        self.vx_l = 0.0
        self.vy_l = 0.0
        self.yaw_local = None
        super().__init__()

    def on_pose(self, m):
        o = m.pose.orientation
        self.yaw_local = math.atan2(2.0 * (o.w * o.z + o.x * o.y), 1.0 - 2.0 * (o.y * o.y + o.z * o.z))
        super().on_pose(m)

    def on_twist(self, m):
        self.vx_l = float(m.twist.linear.x)
        self.vy_l = float(m.twist.linear.y)
        self.v_fwd = self.vx_l
        super().on_twist(m)

    def on_scan(self, m):
        r = np.array(m.ranges, dtype=float)
        a = m.angle_min + np.arange(len(r), dtype=float) * m.angle_increment
        valid = np.isfinite(r) & (r >= max(m.range_min, 0.12)) & (r <= min(m.range_max, 12.0))
        xb = -0.13 - r[valid] * np.cos(a[valid])
        yb = -r[valid] * np.sin(a[valid])
        self._scan_pts_base = np.column_stack((xb, yb))
        self.scan_seq += 1
        super().on_scan(m)

    def get_scan_points_base(self):
        return self._scan_pts_base

    def get_camera_frame(self):
        return self.cam.latest_frame()

    def get_camera_ts(self):
        return self.cam.latest_ts()

    def save_box_diag(self, frame_bgr, box, filename):
        self.cam.save_box_image(frame_bgr, box, filename)

    def save_diag_frame(self, filename, frame_bgr):
        self.cam.save_image(frame_bgr, filename)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--speed-sprint', type=float, default=0.38)
    ap.add_argument('--speed-cruise', type=float, default=0.23)
    ap.add_argument('--speed-zigzag', type=float, default=0.17)
    ap.add_argument('--speed-slalom', type=float, default=0.16)
    ap.add_argument('--speed-parking', type=float, default=0.16)
    ap.add_argument('--kp-v', type=float, default=2.0)
    ap.add_argument('--ki-v', type=float, default=0.8)
    ap.add_argument('--k-vff', type=float, default=2.8)
    ap.add_argument('--max-cross-track', type=float, default=0.45)
    ap.add_argument('--green-box', default='')
    ap.add_argument('--auto-search', default='')
    ap.add_argument('--red-to-green-dy', type=int, default=20)
    ap.add_argument('--start-s0', type=float, default=0.0)
    ap.add_argument('--start-y0', type=float, default=0.0)
    ap.add_argument('--no-lidar-icp', action='store_true')
    ap.add_argument('--use-lidar-icp', action='store_true')
    ap.add_argument('--prearm-wait', type=float, default=40.0)
    ap.add_argument('--countdown', type=float, default=2.0)
    ap.add_argument('--min-front', type=float, default=2.0)
    ap.add_argument('--stop-file', default='/home/orangepi/STOP_TRACK_FULL')
    ap.add_argument('--preflight-only', action='store_true')
    ap.add_argument('--out-prefix', default='/home/orangepi/track_full1')
    args = ap.parse_args()

    out_p = Path(args.out_prefix)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    frames_dir = Path(str(out_p) + '_frames')
    mp4_path = Path(str(out_p) + '_vis.mp4')
    res_json = Path(str(out_p) + '_result.json')
    res_txt = Path(str(out_p) + '_result.txt')
    csv_path = Path(str(out_p) + '_telemetry.csv')

    cfg = FullCourseConfig(
        speed_sprint=args.speed_sprint,
        speed_cruise=args.speed_cruise,
        speed_zigzag=args.speed_zigzag,
        speed_slalom=args.speed_slalom,
        speed_parking=args.speed_parking,
        kp_v=args.kp_v,
        ki_v=args.ki_v,
        k_vff=args.k_vff,
        max_cross_track_m=args.max_cross_track,
        red_to_green_dy=args.red_to_green_dy,
        start_s0=args.start_s0,
        start_y0=args.start_y0,
        use_lidar_icp=(args.use_lidar_icp and not args.no_lidar_icp),
        prearm_wait_s=args.prearm_wait,
        countdown_s=args.countdown,
        min_front_before_arm_m=args.min_front,
        stop_file=args.stop_file,
    )
    if args.green_box:
        vals = [int(v) for v in args.green_box.split(',')]
        if len(vals) == 4:
            cfg.green_box = tuple(vals)
    if args.auto_search:
        vals = [int(v) for v in args.auto_search.split(',')]
        if len(vals) == 4:
            cfg.auto_search = tuple(vals)

    rclpy.init()
    cam = TrackCamera(mp4_path, frames_dir)
    node = FullRaceRunner(cam)
    samples_holder = [None]

    def log_fn(msg):
        print(msg, flush=True)
        cam.set_caption(msg)

    def persist(rep, samples):
        if rep is not None:
            res_json.write_text(json.dumps(rep, ensure_ascii=False, indent=2), encoding='utf-8')
            lines = [
                f"stop_reason={rep.get('stop_reason')} race_state={rep.get('final_race_state')}",
                f"hold_disarm={rep.get('hold_disarm_verified')} skip_end={rep.get('skip_end')}",
                f"drive_time={rep.get('drive_wall_time_s')} final_pose={rep.get('final_pose')}",
                'green_info=' + json.dumps({'box': rep.get('green_box'), 'base_peak': rep.get('green_base_peak'), 'roi': rep.get('green_roi_info')}, ensure_ascii=False),
                'notes=' + json.dumps(rep.get('notes'), ensure_ascii=False),
            ]
            for st in rep.get('state_log', []):
                lines.append('state: ' + json.dumps(st, ensure_ascii=False))
            res_txt.write_text('\n'.join(lines) + '\n', encoding='utf-8')
        if samples:
            with csv_path.open('w', newline='', encoding='utf-8') as f:
                w = csv.writer(f)
                w.writerow(['t', 'x', 'y', 'yaw', 'v', 'w', 'cmd_v', 'cmd_w', 'v_des', 'w_des', 'state', 'reason', 'fx'])
                for s in samples:
                    w.writerow([f"{s['t']:.4f}", f"{s['x']:.5f}", f"{s['y']:.5f}", f"{s['yaw']:.5f}",
                                f"{s['v']:.5f}", f"{s['w']:.5f}", f"{s['cmd_v']:.5f}", f"{s['cmd_w']:.5f}",
                                f"{s['v_des']:.5f}", f"{s['w_des']:.5f}", s['state'], s['reason'], f"{s['fx']:.3f}"])

    def on_sig(signum, frame):
        try:
            node.hard_stop()
            ok = node.verify_hold_disarm(attempts=2, timeout_each=1.5)
        except Exception:
            ok = False
        print(f'SIGNAL_STOP sig={signum} hold_disarm={ok}', flush=True)
        sys.stdout.flush()
        os._exit(6)

    for sg in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sg, on_sig)

    rep = None
    samples = []
    try:
        for c in (node.mode_cli, node.arm_cli, node.pre_cli, node.gp_cli):
            c.wait_for_service(timeout_sec=10.0)

        if args.preflight_only:
            t_scan = time.monotonic()
            while time.monotonic() - t_scan < 8.0:
                need_scan = node.front_clear_x is None or (node.now() - node.scan_rx) > 0.5
                need_cam = node.get_camera_frame() is None
                if not need_scan and not need_cam:
                    break
                node.spin_for(0.1)
            node.spin_for(0.8)
            ps = node.get_params(['ARMING_SKIPCHK', 'MOT_THR_MAX', 'CRUISE_SPEED', 'GPS1_TYPE', 'INS_USE2'])
            frames = []
            t_f = time.monotonic()
            while time.monotonic() - t_f < 2.0 and len(frames) < 6:
                node.spin_for(0.05)
                f = node.get_camera_frame()
                if f is not None:
                    frames.append(f)
            box_info = None
            if frames:
                from track_full_core import auto_locate_green_box, green_excess_map
                box, info = auto_locate_green_box(frames, cfg)
                node.save_diag_frame('preflight_frame.jpg', frames[-1])
                if box:
                    gr = green_excess_map(frames[-1])
                    pk = float(np.max(gr[box[1]:box[3], box[0]:box[2]]))
                    node.save_box_diag(frames[-1], box, 'preflight_box.jpg')
                    box_info = {'box': box, 'info': info, 'cur_peak': round(pk, 2)}
                else:
                    box_info = {'box': None, 'info': info}
            info_out = {
                'status': None if node.status is None else {'mode': node.status.mode, 'armed': node.status.armed, 'failsafe': list(node.status.failsafe)},
                'prearm': node.prearm(), 'params': ps,
                'front_clear_x': node.front_clear_x,
                'scan_age_s': round(node.now() - node.scan_rx, 3) if node.scan_rx else None,
                'camera_frame_ok': bool(frames),
                'light_locate': box_info,
            }
            print('FULL_PREFLIGHT ' + json.dumps(info_out, ensure_ascii=False), flush=True)
            res_json.write_text(json.dumps(info_out, ensure_ascii=False, indent=2), encoding='utf-8')
            return

        rep, samples = run_full_race(node, cfg, log_fn=log_fn)
        samples_holder[0] = samples
        persist(rep, samples)
        print('FULL_FINAL_SUMMARY ' + '\n'.join([
            f"stop_reason={rep.get('stop_reason')} race_state={rep.get('final_race_state')}",
            f"hold_disarm={rep.get('hold_disarm_verified')} skip_end={rep.get('skip_end')}",
            f"drive_time={rep.get('drive_wall_time_s')} final_pose={rep.get('final_pose')}",
        ]), flush=True)
    except Exception as e:
        print('MAIN_ERROR', type(e).__name__, str(e), flush=True)
    finally:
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
