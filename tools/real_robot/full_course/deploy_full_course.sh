#!/usr/bin/env bash
# Deploy the full-course real-robot stack to the Orange Pi without arming or starting any motors.
# Usage: ./deploy_full_course.sh [user@host]
# Env: ROBOT_DIR (default /home/orangepi), EXPECTED_MACHINE_ID (default team robocar machine-id)
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PARENT="$(dirname "$HERE")"
TARGET="${1:-${ROBOT_HOST:-orangepi@10.2.9.83}}"
ROBOT_DIR="${ROBOT_DIR:-/home/orangepi}"
EXPECTED_MACHINE_ID="${EXPECTED_MACHINE_ID:-641b1cf9fd5342b0a1f390814c1bac8c}"
SSH_OPTS=(-o BatchMode=yes -o ConnectTimeout=8)

echo "Checking target $TARGET (no motors will be started)..."
ssh "${SSH_OPTS[@]}" "$TARGET" EXPECTED_MACHINE_ID="$EXPECTED_MACHINE_ID" python3 - <<'PY'
import os

expected = os.environ['EXPECTED_MACHINE_ID']
machine_id = open('/etc/machine-id').read().strip()
assert not expected or machine_id == expected, f'WRONG MACHINE {machine_id}'

running = []
for pid in os.listdir('/proc'):
    if not pid.isdigit():
        continue
    try:
        a = [x.decode(errors='replace') for x in open(f'/proc/{pid}/cmdline', 'rb').read().split(b'\0') if x]
    except Exception:
        continue
    if len(a) > 1 and (a[1].endswith('track_full_real.py') or a[1].endswith('run_track_full.sh')):
        running.append((pid, a[:2]))
assert not running, f'refusing to overwrite while a race is running: {running}'
print('target machine-id OK, no active race runner')
PY

STAGE="$(ssh "${SSH_OPTS[@]}" "$TARGET" mktemp -d /tmp/full_course_stage.XXXXXX)"
cleanup() {
  ssh "${SSH_OPTS[@]}" "$TARGET" rm -rf "$STAGE" >/dev/null 2>&1 || true
}
trap cleanup EXIT

scp -q "${SSH_OPTS[@]}" \
  "$HERE/track_full_core.py" "$HERE/track_full_real.py" "$HERE/track_stage1_real.py" \
  "$HERE/block_avoid.py" "$HERE/full_auto_params.py" "$HERE/fast_go_kimi.py" \
  "$HERE/run_track_full.sh" "$HERE/stop_full_now.sh" "$HERE/codex_guard_check.py" \
  "$PARENT/sprint_brake_real.py" "$PARENT/sprint_brake_core.py" \
  "$TARGET:$STAGE/"
scp -q -r "${SSH_OPTS[@]}" "$HERE/lane_course" "$TARGET:$STAGE/lane_course"

ssh "${SSH_OPTS[@]}" "$TARGET" python3 - "$STAGE" "$ROBOT_DIR" <<'PY'
import os
import shutil
import sys
import time

stage, dst = sys.argv[1], sys.argv[2]
names = [
    'track_full_core.py', 'track_full_real.py', 'track_stage1_real.py', 'block_avoid.py',
    'full_auto_params.py', 'fast_go_kimi.py', 'run_track_full.sh', 'stop_full_now.sh',
    'codex_guard_check.py', 'sprint_brake_real.py', 'sprint_brake_core.py',
]
bdir = os.path.join(dst, 'full_course_deploy_backup_' + time.strftime('%H%M%S'))
os.makedirs(bdir, exist_ok=True)
for n in names:
    old = os.path.join(dst, n)
    if os.path.exists(old):
        shutil.copy2(old, os.path.join(bdir, n))

def atomic_put(src, out, mode):
    tmp = out + '.tmp_deploy'
    shutil.copyfile(src, tmp)
    os.chmod(tmp, mode)
    os.replace(tmp, out)
    compile(open(out).read(), out, 'exec')

for n in names:
    mode = 0o755 if n in ('run_track_full.sh', 'stop_full_now.sh', 'fast_go_kimi.py') else 0o644
    atomic_put(os.path.join(stage, n), os.path.join(dst, n), mode)

lc_dir = os.path.join(dst, 'lane_course')
os.makedirs(lc_dir, exist_ok=True)
for f in ('__init__.py', 'course.py', 'observations.py', 'race.py'):
    src = os.path.join(stage, 'lane_course', f)
    if os.path.exists(os.path.join(lc_dir, f)):
        shutil.copy2(os.path.join(lc_dir, f), os.path.join(bdir, 'lc_' + f))
    atomic_put(src, os.path.join(lc_dir, f), 0o644)

print('deploy complete; backup dir on robot:', bdir)
PY
echo "Done. Deploy only copies files; start a run on the robot only on operator command."
