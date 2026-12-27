#!/usr/bin/env bash
# Deploy verified real-robot scripts into /home/orangepi/ on the target Orange Pi.
# Usage: ./deploy_to_robot.sh orangepi@<ROBOT_IP>
set -euo pipefail

TARGET="${1:-}"
if [ -z "$TARGET" ]; then
  echo "Usage: $0 <user>@<robot_ip>" >&2
  exit 2
fi

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SSH_OPTS=(-o BatchMode=yes -o ConnectTimeout=8)

FILES=(
  "$HERE/obstacle_core.py"
  "$HERE/obstacle_real.py"
  "$HERE/run_obstacle_real.sh"
  "$HERE/sprint_brake_core.py"
  "$HERE/sprint_brake_real.py"
  "$HERE/run_sprint_real.sh"
  "$HERE/calib_turn_sign.py"
  "$HERE/experimental_black_lane/lane_detector.py"
  "$HERE/experimental_black_lane/lane_run_real.py"
  "$HERE/experimental_black_lane/run_lane_real.sh"
)

scp "${SSH_OPTS[@]}" "${FILES[@]}" "${TARGET}:/home/orangepi/"
ssh "${SSH_OPTS[@]}" "${TARGET}" \
  "chmod +x /home/orangepi/run_obstacle_real.sh /home/orangepi/run_sprint_real.sh /home/orangepi/run_lane_real.sh && python3 -m py_compile /home/orangepi/obstacle_core.py /home/orangepi/obstacle_real.py /home/orangepi/sprint_brake_core.py /home/orangepi/sprint_brake_real.py /home/orangepi/calib_turn_sign.py /home/orangepi/lane_detector.py /home/orangepi/lane_run_real.py && echo DEPLOY_OK"
