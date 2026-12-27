#!/bin/bash
source /opt/ros/lyrical/setup.bash
source /home/orangepi/ardu_ws/install/setup.bash
export ROS_DOMAIN_ID=23 ROS2CLI_DISABLE_DAEMON=1

USE_LIDAR=1
for a in "$@"; do
  if [ "$a" = "--no-lidar" ]; then USE_LIDAR=0; fi
done

OWN_LIDAR=0
L_PID=""

lidar_running() {
  python3 -c 'import os,sys
found=False
for p in os.listdir("/proc"):
    if p.isdigit():
        try:
            args=open(f"/proc/{p}/cmdline","rb").read().decode().split("\x00")
            if args and os.path.basename(args[0])=="sllidar_node":
                found=True
        except Exception:
            pass
sys.exit(0 if found else 1)'
}

cleanup_lidar() {
  if [ "$OWN_LIDAR" = "1" ] && [ -n "$L_PID" ]; then
    kill -TERM "$L_PID" 2>/dev/null || true
    sleep 1
    kill -KILL "$L_PID" 2>/dev/null || true
    wait "$L_PID" 2>/dev/null || true
  fi
}
trap cleanup_lidar EXIT INT TERM

if [ "$USE_LIDAR" = "1" ]; then
  if ! lidar_running; then
    timeout -s TERM -k 2 440 ros2 run sllidar_ros2 sllidar_node --ros-args \
      -p serial_port:=/dev/ttyS0 -p serial_baudrate:=460800 -p frame_id:=laser_frame \
      > /tmp/sprint_lidar.log 2>&1 < /dev/null &
    L_PID=$!
    OWN_LIDAR=1
    sleep 4.5
  fi
fi

timeout -s TERM -k 3 380 python3 -u /home/orangepi/sprint_brake_real.py "$@"
