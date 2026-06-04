#!/usr/bin/sh
source $(cd `dirname $0`; pwd)/install/setup.sh
ros2 launch motor_ros setup_node.launch.py
