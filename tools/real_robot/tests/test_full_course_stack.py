"""Offline tests for tools/real_robot/full_course (no ROS, USB or robot required)."""
import ast
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

import numpy as np
import pytest

REPO_ROOT = Path(__file__).resolve().parents[3]
FC_DIR = REPO_ROOT / 'tools' / 'real_robot' / 'full_course'
TOOLS_DIR = REPO_ROOT / 'tools'


def _guard_report(work_dir):
    r = subprocess.run([sys.executable, '-B', str(work_dir / 'codex_guard_check.py')],
                       cwd=str(work_dir), capture_output=True, text=True, timeout=90, check=True)
    payload = r.stdout[r.stdout.index('{'):]
    return json.loads(payload)


def test_offline_guard_check():
    report = _guard_report(FC_DIR)
    assert len(report['cases']) == 9
    assert all(c['passed'] for c in report['cases']), report


def _stage_deploy_tree(tmp_path):
    for name in ('track_full_core.py', 'track_full_real.py', 'track_stage1_real.py',
                 'block_avoid.py', 'codex_guard_check.py'):
        shutil.copy2(FC_DIR / name, tmp_path / name)
    for name in ('sprint_brake_real.py',):
        shutil.copy2(FC_DIR.parent / name, tmp_path / name)
    shutil.copytree(FC_DIR / 'lane_course', tmp_path / 'lane_course')
    return tmp_path


def test_sparse_scan_patch_applies_and_keeps_last_good_scan():
    with tempfile.TemporaryDirectory() as td:
        work = _stage_deploy_tree(Path(td))
        subprocess.run(['git', 'apply', str(FC_DIR / 'patches/track_full_real_sparse_scan.patch')],
                       cwd=str(work), check=True, capture_output=True)
        compile((work / 'track_full_real.py').read_text(), 'track_full_real.py', 'exec')
        report = _guard_report(work)
        assert all(c['passed'] for c in report['cases'])

        tree = ast.parse((work / 'track_full_real.py').read_text())
        cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'FullRaceRunner')
        scan_fn = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'on_scan')
        cls.body = [scan_fn]
        mod = ast.fix_missing_locations(ast.Module(body=[cls], type_ignores=[]))

        class Base:
            def on_scan(self, m):
                self.front_clear_x = 2.5
                self.scan_rx = 100.0

        env = {'np': np, 'math': __import__('math'), 'BaseRunner': Base}
        exec(compile(mod, 'track_full_real.py', 'exec'), env)
        obj = env['FullRaceRunner']()
        obj._scan_pts_base = np.zeros((0, 2), dtype=float)
        obj.scan_seq = 0
        obj.scan_rx = 0.0

        class Msg:
            def __init__(self, ranges):
                self.ranges = ranges
                self.angle_min = -3.14
                self.angle_increment = 0.012
                self.range_min = 0.05
                self.range_max = 12.0

        obj.on_scan(Msg([3.0] * 500))
        good_pts = obj._scan_pts_base.copy()
        good_rx = obj.scan_rx
        seq = obj.scan_seq
        assert len(good_pts) >= 20

        obj.on_scan(Msg([float('inf')] * 495 + [1.0, 2.0]))
        assert np.array_equal(obj._scan_pts_base, good_pts)
        assert obj.scan_rx == good_rx
        assert obj.scan_seq == seq


def test_camera_retry_patch_applies_and_compiles():
    with tempfile.TemporaryDirectory() as td:
        work = Path(td)
        shutil.copy2(FC_DIR / 'track_stage1_real.py', work / 'track_stage1_real.py')
        subprocess.run(['git', 'apply', str(FC_DIR / 'patches/track_stage1_real_cam_retry.patch')],
                       cwd=str(work), check=True, capture_output=True)
        compile((work / 'track_stage1_real.py').read_text(), 'track_stage1_real.py', 'exec')


def test_block_avoid_contract(tmp_path):
    sys.path.insert(0, str(FC_DIR))
    try:
        from block_avoid import BlockAvoider
    finally:
        sys.path.remove(str(FC_DIR))
    av = BlockAvoider()
    rng = np.random.default_rng(1)
    for state in ('BUMPS_ZIGZAG', 'ROADWORKS', 'PARK_IN'):
        out = av.step(0.5, 1.6, 3.0, rng.uniform(-1, 1, (200, 2)) * 0.4, state, 1.0)
        for key in ('active', 'backup', 'pivot', 'hold', 'v_des', 'w_des', 'first_side', 'done'):
            assert key in out
        assert out['backup'] is False

    shutil.copy2(FC_DIR / 'block_avoid.py', tmp_path / 'block_avoid.py')
    subprocess.run(['git', 'apply', str(FC_DIR / 'patches/block_avoid_disable_pivot.patch')],
                   cwd=str(tmp_path), check=True, capture_output=True)
    src = (tmp_path / 'block_avoid.py').read_text()
    compile(src, 'block_avoid.py', 'exec')
    ns = {'__name__': 'ba_nopivot_test'}
    exec(src, ns)
    av2 = ns['BlockAvoider']()
    pts = np.array([[0.15, 0.0], [0.16, 0.01], [0.17, -0.01]] * 10)
    for i in range(40):
        out = av2.step(0.3, 1.7, 3.14, pts, 'ROADWORKS', 2.0 + 0.05 * i)
        assert out['pivot'] is False
        assert out['backup'] is False


@pytest.mark.parametrize('first,occupied', [('left', 'left'), ('left', 'right'), ('right', 'left'), ('right', 'right')])
def test_closed_lap_reaches_done_without_spot_turns(first, occupied):
    from closed_lap_helper import run_lap
    res = run_lap(first, occupied, pivot_off=True)
    assert res['fail'] is None, res
    assert res['end_state'] == 'DONE', res
    assert 'TURN_IN' not in res['states'] and 'TURN_OUT' not in res['states'], res['states']
    assert res['pivot_s'] == 0.0, res
    assert res['score'] == 50 and res['verified'] is True, res
    assert res['wheel_margin_m'] > 0.03, res
    assert res['lap_s'] < 200.0, res
