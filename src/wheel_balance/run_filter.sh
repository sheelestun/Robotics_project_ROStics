#!/bin/bash
set -e
cd "$HOME/balance_ws"
source /opt/ros/lyrical/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=23 PYTHONPATH="$PWD:${PYTHONPATH:-}"
exec ros2 run wheel_balance balance --ros-args -p track_m:=0.165 \
    -r raw_cmd:=/cmd_vel -r balanced_cmd:=/wheel_balance/cmd_vel
