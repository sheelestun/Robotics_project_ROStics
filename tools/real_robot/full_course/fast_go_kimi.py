#!/usr/bin/env python3
"""Fast full-course launcher for the real robocar (run on the Orange Pi by SSH on explicit operator GO).

Stops any leftover track_full_real.py / run_track_full.sh runners from previous attempts so they
never hold /dev/video0 or overlap a new run, removes STOP_TRACK_FULL and starts run_track_full.sh detached.

Usage:
  python3 /home/orangepi/fast_go_kimi.py [--green-box x0,y0,x1,y1] [extra args for run_track_full.sh]

Env overrides (defaults match verified real runs):
  EXPECTED_MACHINE_ID - refuse to run on any other host (default: team robocar machine-id)
  START_S0            - leading axle offset relative to nominal START x=-1.42 (default: -0.1043)
  MIN_FRONT           - minimum front lidar corridor in metres before arm (default: 2.0)
  PREARM_WAIT         - seconds to wait for physical Safety button before arm (default: 90)
"""
import datetime
import os
import signal
import subprocess
import sys
import time

EXPECTED_MACHINE_ID = os.environ.get('EXPECTED_MACHINE_ID', '641b1cf9fd5342b0a1f390814c1bac8c')
ROBOT_DIR = os.environ.get('ROBOT_DIR', '/home/orangepi')


def find_old_runners():
    pids = []
    for pid in os.listdir('/proc'):
        if not pid.isdigit() or int(pid) == os.getpid():
            continue
        try:
            a = [x.decode(errors='replace') for x in open(f'/proc/{pid}/cmdline', 'rb').read().split(b'\0') if x]
        except Exception:
            continue
        if len(a) > 1 and os.path.basename(a[0]).startswith('python') and a[1].endswith('track_full_real.py'):
            pids.append(int(pid))
        elif a and os.path.basename(a[0]) == 'bash' and len(a) > 1 and a[1].endswith('run_track_full.sh'):
            pids.append(int(pid))
    return pids


def main():
    if os.path.exists('/etc/machine-id'):
        machine_id = open('/etc/machine-id').read().strip()
        if EXPECTED_MACHINE_ID and machine_id != EXPECTED_MACHINE_ID:
            raise SystemExit(f'WRONG MACHINE ({machine_id})')

    old = find_old_runners()
    if old:
        for p in old:
            try:
                os.killpg(os.getpgid(p), signal.SIGTERM)
            except Exception:
                try:
                    os.kill(p, signal.SIGTERM)
                except Exception:
                    pass
        t_end = time.monotonic() + 4.0
        while time.monotonic() < t_end and find_old_runners():
            time.sleep(0.2)
        for p in find_old_runners():
            try:
                os.killpg(os.getpgid(p), signal.SIGKILL)
            except Exception:
                pass
        time.sleep(0.5)
    print(f'old_runners_stopped={old}', flush=True)

    stop_f = os.path.join(ROBOT_DIR, 'STOP_TRACK_FULL')
    if os.path.exists(stop_f):
        os.remove(stop_f)

    ts = datetime.datetime.now().strftime('%H%M%S')
    log_path = os.path.join(ROBOT_DIR, f'track_go_{ts}.log')
    prefix = os.path.join(ROBOT_DIR, f'track_go_{ts}')
    cmd = ['bash', os.path.join(ROBOT_DIR, 'run_track_full.sh'),
           '--start-s0', os.environ.get('START_S0', '-0.1043'),
           '--min-front', os.environ.get('MIN_FRONT', '2.0'),
           '--prearm-wait', os.environ.get('PREARM_WAIT', '90'),
           '--out-prefix', prefix]
    green_box = os.environ.get('GREEN_BOX', '').strip()
    if green_box:
        cmd[3:3] = ['--green-box', green_box]
    cmd.extend(sys.argv[1:])

    with open(log_path, 'wb') as lf:
        p = subprocess.Popen(cmd, stdout=lf, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                             cwd=ROBOT_DIR, start_new_session=True)
    with open('/tmp/current_track_log_path.txt', 'w') as f:
        f.write(f'{log_path}\n{prefix}\n{p.pid}\n')
    print(f'GO pid={p.pid} log={log_path}', flush=True)


if __name__ == '__main__':
    main()
