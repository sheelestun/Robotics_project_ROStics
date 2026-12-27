"""Pytest wrapper running verified closed-loop scenario mocks in isolated subprocesses."""
from pathlib import Path
import subprocess
import sys

SCEN_DIR = Path(__file__).resolve().parent / 'mock_scenarios'


def _run_script(filename, marker, timeout=60):
    script = SCEN_DIR / filename
    proc = subprocess.run([sys.executable, str(script)], capture_output=True, text=True, timeout=timeout)
    out = proc.stdout + '\n' + proc.stderr
    assert proc.returncode == 0, f'{filename} exited {proc.returncode}:\n{out[-2000:]}'
    assert marker in out, f'{filename} missing {marker}:\n{out[-2000:]}'


def test_sprint_closed_loop_mock():
    _run_script('test_sprint_mock.py', 'ALL_SPRINT_MOCK_PASSED')


def test_sprint_boost_reapproach_mock():
    _run_script('test_sprint_boost_mock.py', 'ALL_BOOST_MOCK_DONE')


def test_light_and_sprint_faults_mock():
    _run_script('test_light_sprint_mock.py', 'ALL_LIGHT_SPRINT_MOCK_PASSED')


def test_reactive_obstacle_avoidance_mock():
    _run_script('test_obstacle_reactive_mock.py', 'ALL_REACTIVE_AVOIDANCE_MOCK_PASSED', timeout=90)
