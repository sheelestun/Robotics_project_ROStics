#!/bin/bash
# Emergency stop for web button: immediate stop-file + verified Hold/Disarm fallback via SIGINT.
touch /home/orangepi/STOP_TRACK_FULL
(
  sleep 4
  for pid in $(pgrep -f "python3.*track_full_real.py"); do
    if kill -0 "$pid" 2>/dev/null; then
      kill -INT "$pid" 2>/dev/null || true
    fi
  done
  sleep 6
  for pid in $(pgrep -f "python3.*track_full_real.py"); do
    if kill -0 "$pid" 2>/dev/null; then
      kill -TERM "$pid" 2>/dev/null || true
    fi
  done
) >/dev/null 2>&1 &
echo "STOP_REQUESTED"
exit 0
