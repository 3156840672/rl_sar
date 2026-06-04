#!/usr/bin/zsh
source $(cd `dirname $0`; pwd)/install/setup.zsh
ros2 launch dm_imu dm_imu.launch.py & 
ros2 launch motor_ros setup_node.launch.py &
ros2 run toe_dog dogreal &

wait
exit 0
