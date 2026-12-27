#!/bin/bash
source /opt/ros/lyrical/setup.bash
source /home/orangepi/ardu_ws/install/setup.bash
export ROS_DOMAIN_ID=23 ROS2CLI_DISABLE_DAEMON=1
cd /home/orangepi
export PYTHONPATH=/home/orangepi:$PYTHONPATH
timeout -s TERM -k 3 110 python3 -u /home/orangepi/lane_run_real.py
