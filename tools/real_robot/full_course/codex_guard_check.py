"""Offline regression probe. Run with python3 -B codex_guard_check.py in the track folder.
Only run_full_race and the two scan callback bodies are exercised. No ROS, USB or subprocesses.
The control case must reach the fake arm call. Every fault case must refuse, or stop promptly.
"""
import ast
import hashlib
import json
import math
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace

import cv2
import numpy as np


ROOT = Path(__file__).resolve().parent


def source_path(name):
    p = ROOT / name
    return p if p.exists() else (ROOT.parent / name)


sys.path.insert(0, str(ROOT))
from track_full_core import FullCourseConfig, run_full_race

SOURCES = ["track_full_core.py", "track_full_real.py", "sprint_brake_real.py"]


def callback_class(filename, classname, base):
    """Extract on_scan with its real super() chain, without importing either ROS node."""
    tree = ast.parse(source_path(filename).read_text(encoding="utf-8"))
    cls = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == classname)
    scan = next(node for node in cls.body if isinstance(node, ast.FunctionDef) and node.name == "on_scan")
    cls.body = [scan]
    cls.bases = [ast.Name(id="Base", ctx=ast.Load())]
    callback = ast.fix_missing_locations(ast.Module(body=[cls], type_ignores=[]))
    env = dict(globals(), Base=base)
    exec(compile(callback, filename, "exec"), env)
    return env[classname]


BaseRunner = callback_class("sprint_brake_real.py", "Runner", object)
Adapter = callback_class("track_full_real.py", "FullRaceRunner", BaseRunner)


class FakeNode(Adapter):
    def __init__(self, case, marker):
        self.case = case
        self.marker = marker
        self.clock = time.monotonic()
        self.status = SimpleNamespace(armed=False, mode=4, failsafe=[])
        self.w_meas = self.px = self.py = self.v_real = self.gyro_xy = 0.0
        self.vx_l = self.vy_l = 0.0
        self.accel_norm = 9.81
        self.scan_seq = 0
        self.arm_called = False
        self.scan_rx = self.valid_scan_rx = 0.0
        self.front_clear_x = None
        self._scan_pts_base = np.empty((0, 2))
        pre = ROOT / "full_pre1_frames/preflight_frame.jpg"
        self.start_frame = cv2.imread(str(pre)) if pre.exists() else np.full((480, 640, 3), 35, dtype=np.uint8)
        if self.start_frame is None:
            self.start_frame = np.full((480, 640, 3), 35, dtype=np.uint8)
        self.green_frame = self.start_frame.copy()
        self.green_frame[150:161, 41:55] = (0, 230, 0)
        self.drive_start = None
        self.last_nonzero_after_fault = None
        self.spin_for(0.0)

    def now(self):
        return self.clock

    def spin_for(self, seconds):
        self.clock += seconds
        self.status_rx = self.pose_rx = self.imu_rx = self.clock
        driving = self.drive_start is not None
        if not (driving and self.case == "frozen_twist"):
            self.w_stamp = self.twist_rx = self.clock
        if self.case == "drop" and self.scan_seq:
            return
        if driving and self.case == "drop_driving":
            return
        stamp = SimpleNamespace(sec=int(self.clock), nanosec=int(self.clock % 1 * 1e9))
        ranges = [3.0] * 508
        if self.case == "invalid" or (driving and self.case == "invalid_driving"):
            ranges = [math.inf] * 508
        if self.case == "late_obstacle" and self.status.mode == 15:
            ranges = [0.4] * 508
        msg = SimpleNamespace(ranges=ranges, range_min=0.05, range_max=40.0,
                              angle_min=-math.pi, angle_increment=0.01234,
                              header=SimpleNamespace(frame_id="laser_frame", stamp=stamp))
        before = self.scan_rx
        self.on_scan(msg)
        if self.scan_rx != before:
            self.scan_rx = self.clock
        if len(self._scan_pts_base):
            self.valid_scan_rx = self.clock

    def get_scan_points_base(self):
        return self._scan_pts_base

    def get_camera_frame(self):
        return self.green_frame if self.status.armed else self.start_frame

    def get_camera_ts(self):
        return self.clock

    def get_params(self, names):
        return {"ARMING_SKIPCHK": 0.0}

    def prearm(self):
        return "true"

    def set_mode(self, mode):
        self.status.mode = mode
        if self.case == "stop_guided":
            self.marker.touch()
        self.spin_for(0.01)
        return True

    def set_arm(self, armed):
        self.arm_called = True
        self.status.armed = armed
        if self.case not in ("invalid_driving", "drop_driving", "frozen_twist"):
            raise RuntimeError("offline arm sentinel")
        return True

    def drain(self):
        pass

    def send_twist(self, v, w):
        if v or w:
            if self.drive_start is None:
                self.drive_start = self.clock
            self.last_nonzero_after_fault = self.clock - self.drive_start
        if self.drive_start is not None and self.clock - self.drive_start > 1.5:
            self.marker.touch()

    def hard_stop(self):
        pass

    def verify_hold_disarm(self, **kwargs):
        self.status.armed = False
        self.status.mode = 4
        return True


def run_case(case):
    with tempfile.TemporaryDirectory() as tmp:
        marker = Path(tmp) / "STOP"
        if case == "stop_before_core":
            marker.touch()
        cfg = FullCourseConfig(stop_file=str(marker), green_box=(41, 150, 55, 161))
        node = FakeNode(case, marker)
        log = []
        report, samples = run_full_race(node, cfg, log.append)
        if case in ("invalid_driving", "drop_driving", "frozen_twist"):
            ok = node.drive_start is not None and node.last_nonzero_after_fault <= 0.65
        else:
            ok = node.arm_called == (case == "control")
        notes = report.get("notes", [])
        if any("AttributeError" in n or "TypeError" in n or "NameError" in n for n in notes):
            ok = False
        return dict(case=case, passed=ok, fake_arm_called=node.arm_called,
                    valid_points=len(node.get_scan_points_base()),
                    last_nonzero_s=node.last_nonzero_after_fault,
                    stop_reason=report.get("stop_reason"), notes=notes)


if __name__ == "__main__":
    cases = ["control", "stop_before_core", "stop_guided", "invalid", "drop", "late_obstacle",
             "invalid_driving", "drop_driving", "frozen_twist"]
    print(json.dumps({"sha256": {s: hashlib.sha256(source_path(s).read_bytes()).hexdigest() for s in SOURCES},
                      "cases": [run_case(case) for case in cases]}, indent=2))