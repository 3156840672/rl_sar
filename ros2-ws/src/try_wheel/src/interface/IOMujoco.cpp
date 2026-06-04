/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/
#include "interface/IOMujoco.h"
// #include "interface/KeyBoard.h"
// #include "interface/WirelessHandle.h"
#include <iostream>
#include <unistd.h>
#include <csignal>

// namespace {
// constexpr int kFrontLeftWheelMotorIndex = 3;
// }



IOMujoco::~IOMujoco(){
    delete cmdPanel;
}
std::vector<mjtNum> IOMujoco::get_sensor_data(const std::string &sensor_name)
{
  int sensor_id = mj_name2id(_model, mjOBJ_SENSOR, sensor_name.c_str());
  if (sensor_id == -1)
  {
    std::cout << "no found sensor" << std::endl;
    return std::vector<mjtNum>();
  }
  int data_pos = 0;
  for (int i = 0; i < sensor_id; i++)
  {
    data_pos += _model->sensor_dim[i];
  }
  std::vector<mjtNum> sensor_data(_model->sensor_dim[sensor_id]);
  for (int i = 0; i < sensor_data.size(); i++)
  {
    sensor_data[i] = _data->sensordata[data_pos + i];
  }
  return sensor_data;
}
float IOMujoco::pd_control(float target_q,float q,float kp,float target_dq,float dq,float kd){
    float tau=(target_q - q) * kp + (target_dq - dq) * kd;
    return tau;
}
void IOMujoco::sendRecv( LowlevelCmd *cmd, LowlevelState *state) {
    recv(state);
    std::cout<<"pose:::";

    for(int i=0; i < 16; i++){
        std::cout<<cmd->motorCmd[i].q<<" ";

        cmd->motorCmd[i].tau=pd_control(
        cmd->motorCmd[i].q,state->motorState[i].q,cmd->motorCmd[i].Kp,cmd->motorCmd[i].dq,state->motorState[i].dq,cmd->motorCmd[i].Kd);
    }

    state->userCmd = cmdPanel->getUserCmd();
    state->userValue = cmdPanel->getUserValue();
}
void IOMujoco::send( LowlevelCmd *lowCmd) {
    // std::cout << "send";
    for(int i=0; i < 16; i++){
        std::cout<<lowCmd->motorCmd[i].tau<<" ";
        // if(i == kFrontLeftWheelMotorIndex){
        //     _data->ctrl[i] = 0;
        //     continue;
        // }
        _data->ctrl[i] = lowCmd->motorCmd[i].tau;
    }
}

void IOMujoco::recv(LowlevelState *state){
    for (size_t i = 0; i < 16; i++)
    {
        state->motorState[i].q = _data->sensordata[i];
    }
    for (size_t i = 16; i < 32; i++)
    {
        state->motorState[i-16].dq = _data->sensordata[i];
    }
    for (size_t i = 32; i < 48; i++)
    {
        state->motorState[i-32].tauEst = _data->sensordata[i];
    }
    
    std::cout<<std::endl;
    auto base_quat = get_sensor_data( "orientation");
    auto base_accel = get_sensor_data( "linear-acceleration");
    auto base_gyr = get_sensor_data("angular-velocity");
    auto base_line = get_sensor_data("base_lin_vel");
    for(int i=0; i < 3; ++i){
        state->imu.quaternion[i] = base_quat[i];
        state->imu.accelerometer[i] = base_accel[i];
        state->imu.gyroscope[i] = base_gyr[i];
        state->imu.line[i] = base_line[i];
    }
    state->imu.quaternion[3] = base_quat[3];
    std::cout<<"imu:";
    for (size_t i = 0; i < 3; i++)
    {
        std::cout<<state->imu.gyroscope[i]<<" ";
    }
    std::cout<<std::endl;

    // std::cout<<"imux:"<<state->imu.accelerometer[0]<<"\ty:"<<state->imu.accelerometer[1]<<"\tz:"<<state->imu.accelerometer[2]<<std::endl;
}
