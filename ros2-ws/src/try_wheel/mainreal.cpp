
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <cstdio>
#include <cstring>
#ifdef ROBOT_TYPE_T1
#include "interface/IOROS_lz.h"
#endif
#ifdef ROBOT_TYPE_T3
#include "interface/IOROS_dm.h"
#endif
#include <control/CtrlComponents.h>
#include <FSM/FSM.h>
#include <string>
#include <iostream>
#include <control/ControlFrame.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <thread>
#include <yaml-cpp/yaml.h>
#include <signal.h>

Eigen::Vector3d quat_rotate_inverse(const Eigen::Vector4d& q, const Eigen::Vector3d& v) {
    double q_w = q[3];
    Eigen::Vector3d q_vec(q[0], q[1], q[2]);
    Eigen::Vector3d a = v * (2.0 * q_w * q_w - 1.0);

    Eigen::Vector3d b = q_vec.cross(v) * 2.0 * q_w;

    Eigen::Vector3d c = q_vec * (q_vec.transpose() * v) * 2.0;
    return a - b + c;
}
bool running = true;
void ShutDown(int sig)
{
    std::cout << "stop the controller" << std::endl;
    running = false;
    rclcpp::shutdown();

}

void setProcessScheduler()
{
    pid_t pid = getpid();
    sched_param param;
    param.sched_priority = sched_get_priority_max(SCHED_FIFO);
    if (sched_setscheduler(pid, SCHED_FIFO, &param) == -1)
    {
        std::cout << "[ERROR] Function setProcessScheduler failed." << std::endl;
    }
}
Vec3 quaternion_to_euler_array(Eigen::Quaterniond quat){
    double x = quat.x();
    double y = quat.y();
    double z = quat.z();
    double w = quat.w();
    double t0, t1, t2, t3,t4;
    double roll_x, pitch_y, yaw_z;
    t0 = +2.0 * (w * x + y * z);
    t1 = +1.0 - 2.0 * (x * x + y * y);
    roll_x = std::atan2(t0, t1);

    t2 = +2.0 * (w * y - z * x);
    t2 = std::max(-1.0, std::min(t2, 1.0));
    pitch_y =  std::asin(t2);

    t3 = +2.0 * (w * z + x * y);
    t4 = +1.0 - 2.0 * (y * y + z * z);
    yaw_z =  std::atan2(t3, t4);
    return {roll_x, pitch_y, yaw_z};
}
// main function
int main(int argc, char** argv) {
    setProcessScheduler();
    rclcpp::init(argc, argv);

    LowlevelCmd *lowCmd = new LowlevelCmd();
    LowlevelState *lowState = new LowlevelState();

    IOInterface *ioInter;
    CtrlPlatform ctrlPlat;

#ifdef ROBOT_TYPE_T1
    ioInter = new IOROS_lz();
#endif
#ifdef ROBOT_TYPE_T3
    ioInter = new IOROS_dm();
#endif
    ctrlPlat = CtrlPlatform::REALROBOT;
    CtrlComponents *ctrlComp = new CtrlComponents(ioInter);
    ctrlComp->ctrlPlatform = ctrlPlat;
    ctrlComp->dt = 0.02;
    ctrlComp->running = &running;
    ctrlComp->robotModel = new ToeRobot();
    ControlFrame ctrlFrame(ctrlComp);

    // Spin ROS2 callbacks in a background thread
#ifdef ROBOT_TYPE_T1
    auto node = static_cast<IOROS_lz*>(ioInter)->node_;
    rclcpp::executors::MultiThreadedExecutor::SharedPtr executor =
        std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
    executor->add_node(node);
    executor->add_node(ctrlFrame._FSMController->_stateList.rl->lomo_node_);
    std::thread spin_thread([executor]() { executor->spin(); });
#endif

    signal(SIGINT, ShutDown);
    while (running) {
        ctrlFrame.run();
    }
    rclcpp::shutdown();
#ifdef ROBOT_TYPE_T1
    if (spin_thread.joinable()) {
        spin_thread.join();
    }
#endif
    delete ctrlComp;
    return 0;
}
