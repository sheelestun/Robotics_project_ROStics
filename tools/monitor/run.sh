#!/bin/bash
set -e
cd "$(dirname "$0")"
source /opt/ros/lyrical/setup.bash
source ~/ardu_ws/install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=23 ROS2CLI_DISABLE_DAEMON=1
exec python3 server.py
