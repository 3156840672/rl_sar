/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/

#include "interface/IOROS_lz.h"
#include <iostream>
#include <unistd.h>
#include <csignal>
#include <geometry_msgs/msg/twist.hpp>

void IOROS_lz::RosShutDown(int sig){
    RCLCPP_INFO(node_->get_logger(), "ROS interface shutting down!");
    rclcpp::shutdown();
}


IOROS_lz::IOROS_lz():IOInterface() {
    node_ = std::make_shared<rclcpp::Node>("dog_interface");
    tfBuffer = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    tfListener = std::make_shared<tf2_ros::TransformListener>(*tfBuffer);

    initRecv();

    usleep(300000);     //wait for subscribers start
    // initialize publisher
    initSend();

    cmdPanel = new WirelessHandle();
}
IOROS_lz::~IOROS_lz(){

    delete cmdPanel;
    std::cout<<"1111"<<std::endl;

}

void IOROS_lz::sendRecv( LowlevelCmd *cmd, LowlevelState *state) {
    // send(cmd);
    recv(state);
    std::cout<<"pose:\t";
    for (size_t i = 12; i < 16; i++)
    {
        std::cout<<"\t"<<_lowState.motorState[i].q;
    }

    std::cout<<std::endl;
    state->userCmd = cmdPanel->getUserCmd();
    state->userValue = cmdPanel->getUserValue();
}
void IOROS_lz::send( LowlevelCmd *cmd) {
    motor_ros::msg::Command dm_cmd_msg_;

    for (int i = 0; i <16; i++) {
        dm_cmd_msg_.pos.push_back(cmd->motorCmd[i].q);
        dm_cmd_msg_.tau.push_back(cmd->motorCmd[i].tau);
        dm_cmd_msg_.vel.push_back(cmd->motorCmd[i].dq);
        dm_cmd_msg_.kp.push_back(cmd->motorCmd[i].Kp);
        dm_cmd_msg_.kd.push_back(cmd->motorCmd[i].Kd);
    }

    std::cout<<std::endl;
    servo_pub_->publish(dm_cmd_msg_);
}
void IOROS_lz::recv(LowlevelState *state){
    for(int i(0); i < 16; ++i){
        state->motorState[i].q = _lowState.motorState[i].q;
        state->motorState[i].dq = _lowState.motorState[i].dq;
        state->motorState[i].tauEst = _lowState.motorState[i].tauEst;
    }

    for(int i(0); i < 3; ++i){
        state->imu.quaternion[i] = _lowState.imu.quaternion[i];
        state->imu.accelerometer[i] = _lowState.imu.accelerometer[i];
        state->imu.gyroscope[i] = _lowState.imu.gyroscope[i];
    }
    state->imu.quaternion[3] = _lowState.imu.quaternion[3];
    state->barrier = _lowState.barrier;

}

void IOROS_lz::initRecv(){
    imu_sub_ = node_->create_subscription<sensor_msgs::msg::Imu>(
        "/imu", 10, std::bind(&IOROS_lz::imuCallback, this, std::placeholders::_1));
    servo_sub_ = node_->create_subscription<motor_ros::msg::State>(
        "/dm_states", 10, std::bind(&IOROS_lz::MotorStateCallback, this, std::placeholders::_1));
    barrier_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10, std::bind(&IOROS_lz::Barrier_error_radar, this, std::placeholders::_1));

    rclcpp::sleep_for(std::chrono::seconds(1));

}
void IOROS_lz::initSend(){
    servo_pub_ = node_->create_publisher<motor_ros::msg::Command>("/dm_cmd", 10);
}

void IOROS_lz::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg){
    _lowState.imu.quaternion[0] = msg->orientation.w;
    _lowState.imu.quaternion[1] = msg->orientation.x;
    _lowState.imu.quaternion[2] = msg->orientation.y;
    _lowState.imu.quaternion[3] = msg->orientation.z;

    _lowState.imu.gyroscope[0] = msg->angular_velocity.x;
    _lowState.imu.gyroscope[1] = msg->angular_velocity.y;
    _lowState.imu.gyroscope[2] = msg->angular_velocity.z;

    _lowState.imu.accelerometer[0] = msg->linear_acceleration.x;
    _lowState.imu.accelerometer[1] = msg->linear_acceleration.y;
    _lowState.imu.accelerometer[2] = msg->linear_acceleration.z;
}
void IOROS_lz::MotorStateCallback(const motor_ros::msg::State::SharedPtr msg){

    for (size_t i = 0; i < 16; i++)
    {
        _lowState.motorState[i].q = msg->pos[i];
        _lowState.motorState[i].dq = msg->vel[i];
        _lowState.motorState[i].tauEst = msg->tau[i];
    }

}

Eigen::Vector3d IOROS_lz::quat_rotate_inverse(const Eigen::Vector4d& q, const Eigen::Vector3d& v) {
    double q_w = q[3];
    Eigen::Vector3d q_vec(q[0], q[1], q[2]);
    Eigen::Vector3d a = v * (2.0 * q_w * q_w - 1.0);

    Eigen::Vector3d b = q_vec.cross(v) * 2.0 * q_w;

    Eigen::Vector3d c = q_vec * (q_vec.transpose() * v) * 2.0;
    return a - b + c;
}
void IOROS_lz::printTransform(const std::string& target,
                   const geometry_msgs::msg::TransformStamped& transform) {
    double x = transform.transform.translation.x;
    double y = transform.transform.translation.y;
    double z = transform.transform.translation.z;

    double roll, pitch, yaw;
    quaternionToEuler(transform.transform.rotation, roll, pitch, yaw);

    walk_x = z*100;
    std::cout<<"walk_x::::"<<walk_x<<std::endl;
    walk_yaw = rad2deg(pitch);
}
void IOROS_lz::quaternionToEuler(const geometry_msgs::msg::Quaternion& q,
                      double& roll, double& pitch, double& yaw) {
    tf2::Quaternion tf_q(q.x, q.y, q.z, q.w);
    tf2::Matrix3x3 m(tf_q);
    m.getRPY(roll, pitch, yaw);
}
double IOROS_lz::rad2deg(double rad) {
    return rad * 180.0 / M_PI;
}
void IOROS_lz::checkConnection() {
}
void IOROS_lz::Barrier_error_radar(const geometry_msgs::msg::Twist::SharedPtr msg){
    _lowState.barrier.change_next = true;
    _lowState.barrier.x = msg->linear.x;
    _lowState.barrier.y = msg->linear.y;
    _lowState.barrier.yaw = msg->angular.z;
}
