/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/
#ifndef IOMUJOCO_H
#define IOMUJOCO_H

#include "interface/IOInterface.h"
#include <mujoco/mujoco.h>
#include <string>
// #include "interface/KeyBoard.h"
#include "interface/WirelessHandle.h"
class IOMujoco : public IOInterface{
public:
    IOMujoco(mjData *data,mjModel* model):_data(data),_model(model){
        std::cout<<"generate interfaces"<<std::endl;
        if (1)
        {
            cmdPanel = new WirelessHandle();
        }
        // else{
        //     cmdPanel = new KeyBoard();
        // }
    }
    ~IOMujoco();
    void sendRecv(LowlevelCmd *cmd, LowlevelState *state);
    void send(LowlevelCmd *cmd);
    void recv(LowlevelState *state);
private:
    mjData* _data;
    mjModel* _model;
    float pd_control(float target_q,float q,float kp,float target_dq,float dq,float kd);
    std::vector<mjtNum> get_sensor_data(const std::string &sensor_name);
    int new_id[16]={0,1,2,12,3,4,5,13,6,7,8,14,9,10,11,15};
};

#endif