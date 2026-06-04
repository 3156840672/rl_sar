#!/usr/bin/zsh
source $(cd `dirname $0`; pwd)/install/setup.zsh
ros2 launch dm_imu dm_imu.launch.py
