 
 ./build.sh -mj  

./cmake_build/bin/rl_sim_mujoco dog1 scene  

手柄按键 A进入站立，B恢复初始状态，LB+X失能，RB+DPadUp进入强化学习控制


cd ros2-ws/
colcon build
bash motor.sh

ros2 topic echo /dm_states

./cmake_build/bin/rl_real_dog2