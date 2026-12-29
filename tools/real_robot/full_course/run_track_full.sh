#!/bin/bash
# Full-course AutoRace 2026 run on real robot (local execution on Orange Pi, isolated DDS on LOCALHOST).
source /opt/ros/lyrical/setup.bash
source /home/orangepi/ardu_ws/install/setup.bash
export ROS_DOMAIN_ID=23 ROS2CLI_DISABLE_DAEMON=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

cd /home/orangepi
export PYTHONPATH=/home/orangepi:$PYTHONPATH

BAG_PID=""
OWN_LIDAR=0
L_PID=""

lidar_running() {
  python3 - << 'PYEOF'
import os, sys
found = False
for p in os.listdir('/proc'):
    if p.isdigit():
        try:
            args = open(f'/proc/{p}/cmdline', 'rb').read().decode().split('\x00')
            if args and os.path.basename(args[0]) == 'sllidar_node':
                found = True
        except Exception:
            pass
sys.exit(0 if found else 1)
PYEOF
}

cleanup_all() {
  rm -f /home/orangepi/rosticks-setup/monitor/pause-camera 2>/dev/null || true
  if [ -n "$BAG_PID" ]; then
    kill -INT "$BAG_PID" 2>/dev/null || true
    sleep 2
    kill -TERM "$BAG_PID" 2>/dev/null || true
    wait "$BAG_PID" 2>/dev/null || true
  fi
  if [ "$OWN_LIDAR" = "1" ] && [ -n "$L_PID" ]; then
    kill -TERM "$L_PID" 2>/dev/null || true
    sleep 1
    kill -KILL "$L_PID" 2>/dev/null || true
    wait "$L_PID" 2>/dev/null || true
  fi
}
trap cleanup_all EXIT INT TERM

if ! lidar_running; then
  timeout -s TERM -k 2 440 ros2 run sllidar_ros2 sllidar_node --ros-args \
    -p serial_port:=/dev/ttyS0 -p serial_baudrate:=460800 -p frame_id:=laser_frame \
    > /tmp/full_lidar.log 2>&1 < /dev/null &
  L_PID=$!
  OWN_LIDAR=1
  sleep 4.5
fi

PAUSED_CAM_FOR_RUN=0
if [ ! -e /home/orangepi/rosticks-setup/monitor/pause-camera ]; then
  PAUSED_CAM_FOR_RUN=1
fi
touch /home/orangepi/rosticks-setup/monitor/pause-camera 2>/dev/null || true
sleep 3

IS_PREFLIGHT=0
for a in "$@"; do
  if [ "$a" = "--preflight-only" ]; then IS_PREFLIGHT=1; fi
done

if [ "$IS_PREFLIGHT" = "0" ]; then
  OUT_BASE="/home/orangepi/track_full_bag"
  PREV=""
  for a in "$@"; do
    if [ "$PREV" = "--out-prefix" ]; then OUT_BASE="${a}_bag"; fi
    PREV="$a"
  done
  BAG_DIR="${OUT_BASE}_$(date +%H%M%S)"
  # Lyrical rosbag2 uses --topics flag
  timeout -s INT -k 5 420 ros2 bag record -o "$BAG_DIR" --topics /scan /ap/cmd_vel /ap/status \
    > /tmp/full_bag.log 2>&1 < /dev/null &
  BAG_PID=$!
fi

timeout -s TERM -k 6 390 python3 -u /home/orangepi/track_full_real.py "$@"
