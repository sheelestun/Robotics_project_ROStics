#!/usr/bin/env python3
"""ROS adapter + CLI for AutoRace 2026 real track station 1 (ESP32 pole) + station 2 (sprint/brake)."""
import argparse
import csv
import json
import os
from pathlib import Path
import signal
import sys
import threading
import time

import cv2
import rclpy

from sprint_brake_real import Runner as BaseRunner
from track_stage1_core import TrackStage1Config, run_track_stage1


class TrackCamera:
    def __init__(self, mp4_path, frames_dir, fps=15.0):
        self.mp4_path = str(mp4_path)
        self.frames_dir = Path(frames_dir)
        self.frames_dir.mkdir(parents=True, exist_ok=True)
        self.fps = fps
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._caption = 'init'
        self._frame = None
        self._frame_ts = 0.0
        self._ready = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def set_caption(self, text):
        with self._lock:
            self._caption = text

    def latest_frame(self):
        with self._lock:
            return None if self._frame is None else self._frame.copy()

    def latest_ts(self):
        with self._lock:
            return self._frame_ts

    def save_box_image(self, src_bgr, box, filename):
        img = src_bgr.copy()
        x0, y0, x1, y1 = box
        cv2.rectangle(img, (x0, y0), (x1, y1), (0, 255, 0), 1)
        cv2.imwrite(str(self.frames_dir / filename), img)

    def save_image(self, src_bgr, filename):
        cv2.imwrite(str(self.frames_dir / filename), src_bgr)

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
                print('TRACK_CAM cannot open /dev/video0', flush=True)
                return
            tw = time.monotonic()
            while time.monotonic() - tw < 0.6 and not self._stop.is_set():
                ok_w, raw_w = cap.read()
                if ok_w and raw_w is not None:
                    with self._lock:
                        self._frame = raw_w.copy()
                        self._frame_ts = time.monotonic()
                    self._ready.set()
            t0 = time.monotonic()
            next_save = 0.0
            while not self._stop.is_set():
                ok, raw = cap.read()
                if not ok or raw is None:
                    time.sleep(0.01)
                    continue
                ts = time.monotonic()
                t_rel = ts - t0
                with self._lock:
                    self._frame = raw.copy()
                    self._frame_ts = ts
                    txt = self._caption
                self._ready.set()
                out = raw.copy()
                cv2.putText(out, f'{t_rel:.2f}s {txt[:70]}', (6, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2)
                if writer is None:
                    writer = cv2.VideoWriter(self.mp4_path, cv2.VideoWriter_fourcc(*'mp4v'), self.fps, (out.shape[1], out.shape[0]))
                if writer is not None:
                    writer.write(out)
                if t_rel >= next_save:
                    next_save = t_rel + 1.0
                    cv2.imwrite(str(self.frames_dir / f'f_{t_rel:05.2f}.jpg'), out)
        except Exception as e:
            print(f'TRACK_CAM error {type(e).__name__}: {e}', flush=True)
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


class TrackRunner(BaseRunner):
    def __init__(self, cam):
        self.cam = cam
        super().__init__()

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
    ap.add_argument('--sprint', type=float, default=0.50)
    ap.add_argument('--brake-target', type=float, default=2.70)
    ap.add_argument('--hold-needed', type=float, default=1.30)
    ap.add_argument('--after-brake', choices=['stop', 'curve'], default='stop')
    ap.add_argument('--curve-extra-m', type=float, default=0.85)
    ap.add_argument('--green-box', default='')
    ap.add_argument('--green-timeout', type=float, default=120.0)
    ap.add_argument('--prearm-wait', type=float, default=35.0)
    ap.add_argument('--min-front', type=float, default=2.45)
    ap.add_argument('--countdown', type=float, default=2.0)
    ap.add_argument('--allow-motion-front-min', type=float, default=1.0)
    ap.add_argument('--preflight-only', action='store_true')
    ap.add_argument('--out-prefix', default='/home/orangepi/track_s12')
    args = ap.parse_args()

    out_p = Path(args.out_prefix)
    out_p.parent.mkdir(parents=True, exist_ok=True)
    frames_dir = Path(str(out_p) + '_frames')
    mp4_path = Path(str(out_p) + '_vis.mp4')
    res_json = Path(str(out_p) + '_result.json')
    res_txt = Path(str(out_p) + '_result.txt')
    csv_path = Path(str(out_p) + '_telemetry.csv')

    cfg = TrackStage1Config(
        sprint_speed=args.sprint,
        brake_target=args.brake_target,
        zone_start=args.brake_target - 0.16,
        zone_end=args.brake_target + 0.20,
        hold_needed_s=args.hold_needed,
        after_brake=args.after_brake,
        curve_extra_m=args.curve_extra_m,
        green_timeout_s=args.green_timeout,
        prearm_wait_s=args.prearm_wait,
        min_front_needed_m=args.min_front,
        countdown_s=args.countdown,
        allow_motion_front_min_m=args.allow_motion_front_min,
    )
    cfg.max_d_cap = max(6.0, args.brake_target + cfg.curve_extra_m + 3.0)
    if args.green_box:
        vals = [int(v) for v in args.green_box.split(',')]
        if len(vals) == 4:
            cfg.green_box = tuple(vals)

    rclpy.init()
    cam = TrackCamera(mp4_path, frames_dir)
    node = TrackRunner(cam)

    def log_fn(msg):
        print(msg, flush=True)
        cam.set_caption(msg)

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
            f = node.get_camera_frame()
            box_info = None
            if f is not None:
                from track_stage1_core import locate_green_box
                box, info = locate_green_box([f], cfg)
                node.save_diag_frame('preflight_frame.jpg', f)
                box_info = {'box': box, 'info': info}
                if box:
                    node.save_box_diag(f, box, 'preflight_box.jpg')
            info_out = {
                'status': None if node.status is None else {'mode': node.status.mode, 'armed': node.status.armed, 'failsafe': list(node.status.failsafe)},
                'prearm': node.prearm(),
                'params': ps,
                'front_clear_x': node.front_clear_x,
                'scan_age_s': round(node.now() - node.scan_rx, 3) if node.scan_rx else None,
                'camera_frame_ok': f is not None,
                'light_locate': box_info,
            }
            print('PREFLIGHT_RESULT ' + json.dumps(info_out, ensure_ascii=False), flush=True)
            res_json.write_text(json.dumps(info_out, ensure_ascii=False, indent=2), encoding='utf-8')
            return

        rep, samples = run_track_stage1(node, cfg, log_fn=log_fn)
        cam.stop()
        res_json.write_text(json.dumps(rep, ensure_ascii=False, indent=2), encoding='utf-8')
        lines = [
            f"stop_reason={rep.get('stop_reason')}",
            f"hold_disarm={rep.get('hold_disarm_verified')} skip_end={rep.get('skip_end')}",
            f"final_d={rep.get('final_d_m')} final_y={rep.get('final_y_m')} final_psi={rep.get('final_psi_deg')} drive_time={rep.get('drive_wall_time_s')}",
            'physical_metrics=' + json.dumps(rep.get('physical_metrics'), ensure_ascii=False),
            'station1_real_metrics=' + json.dumps(rep.get('station1_real_metrics'), ensure_ascii=False),
            'notes=' + json.dumps(rep.get('notes'), ensure_ascii=False),
        ]
        for st in rep.get('state_log', []):
            lines.append('state: ' + json.dumps(st, ensure_ascii=False))
        res_txt.write_text('\n'.join(lines) + '\n', encoding='utf-8')
        with csv_path.open('w', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            w.writerow(['t', 'd', 'y', 'psi', 'v', 'w', 'cmd_v', 'cmd_w', 'state', 'fx', 'light'])
            for s in samples:
                w.writerow([f"{s['t']:.4f}", f"{s['d']:.5f}", f"{s['y']:.5f}", f"{s['psi']:.5f}",
                            f"{s['v']:.5f}", f"{s['w']:.5f}", f"{s['cmd_v']:.5f}", f"{s['cmd_w']:.5f}",
                            s['state'], f"{s['fx']:.3f}", s['light']])
        print('FINAL_TRACK_SUMMARY ' + '\n'.join(lines[:6]), flush=True)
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
