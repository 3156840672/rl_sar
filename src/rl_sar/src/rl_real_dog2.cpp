/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

#include "rl_real_dog2.hpp"

#include <cmath>
#include <cstring>
#include <fstream>

// ============================================================================
// DM IMU CRC16 table (CCITT, polynomial 0x1021, init 0xFFFF)
// ============================================================================
static const uint16_t CRC16_TABLE[256] = {
    0x0000,0x1021,0x2042,0x3063,0x4084,0x50A5,0x60C6,0x70E7,0x8108,0x9129,0xA14A,0xB16B,0xC18C,0xD1AD,0xE1CE,0xF1EF,
    0x1231,0x0210,0x3273,0x2252,0x52B5,0x4294,0x72F7,0x62D6,0x9339,0x8318,0xB37B,0xA35A,0xD3BD,0xC39C,0xF3FF,0xE3DE,
    0x2462,0x3443,0x0420,0x1401,0x64E6,0x74C7,0x44A4,0x5485,0xA56A,0xB54B,0x8528,0x9509,0xE5EE,0xF5CF,0xC5AC,0xD58D,
    0x3653,0x2672,0x1611,0x0630,0x76D7,0x66F6,0x5695,0x46B4,0xB75B,0xA77A,0x9719,0x8738,0xF7DF,0xE7FE,0xD79D,0xC7BC,
    0x48C4,0x58E5,0x6886,0x78A7,0x0840,0x1861,0x2802,0x3823,0xC9CC,0xD9ED,0xE98E,0xF9AF,0x8948,0x9969,0xA90A,0xB92B,
    0x5AF5,0x4AD4,0x7AB7,0x6A96,0x1A71,0x0A50,0x3A33,0x2A12,0xDBFD,0xCBDC,0xFBBF,0xEB9E,0x9B79,0x8B58,0xBB3B,0xAB1A,
    0x6CA6,0x7C87,0x4CE4,0x5CC5,0x2C22,0x3C03,0x0C60,0x1C41,0xEDAE,0xFD8F,0xCDEC,0xDDCD,0xAD2A,0xBD0B,0x8D68,0x9D49,
    0x7E97,0x6EB6,0x5ED5,0x4EF4,0x3E13,0x2E32,0x1E51,0x0E70,0xFF9F,0xEFBE,0xDFDD,0xCFFC,0xBF1B,0xAF3A,0x9F59,0x8F78,
    0x9188,0x81A9,0xB1CA,0xA1EB,0xD10C,0xC12D,0xF14E,0xE16F,0x1080,0x00A1,0x30C2,0x20E3,0x5004,0x4025,0x7046,0x6067,
    0x83B9,0x9398,0xA3FB,0xB3DA,0xC33D,0xD31C,0xE37F,0xF35E,0x02B1,0x1290,0x22F3,0x32D2,0x4235,0x5214,0x6277,0x7256,
    0xB5EA,0xA5CB,0x95A8,0x8589,0xF56E,0xE54F,0xD52C,0xC50D,0x34E2,0x24C3,0x14A0,0x0481,0x7466,0x6447,0x5424,0x4405,
    0xA7DB,0xB7FA,0x8799,0x97B8,0xE75F,0xF77E,0xC71D,0xD73C,0x26D3,0x36F2,0x0691,0x16B0,0x6657,0x7676,0x4615,0x5634,
    0xD94C,0xC96D,0xF90E,0xE92F,0x99C8,0x89E9,0xB98A,0xA9AB,0x5844,0x4865,0x7806,0x6827,0x18C0,0x08E1,0x3882,0x28A3,
    0xCB7D,0xDB5C,0xEB3F,0xFB1E,0x8BF9,0x9BD8,0xABBB,0xBB9A,0x4A75,0x5A54,0x6A37,0x7A16,0x0AF1,0x1AD0,0x2AB3,0x3A92,
    0xFD2E,0xED0F,0xDD6C,0xCD4D,0xBDAA,0xAD8B,0x9DE8,0x8DC9,0x7C26,0x6C07,0x5C64,0x4C45,0x3CA2,0x2C83,0x1CE0,0x0CC1,
    0xEF1F,0xFF3E,0xCF5D,0xDF7C,0xAF9B,0xBFBA,0x8FD9,0x9FF8,0x6E17,0x7E36,0x4E55,0x5E74,0x2E93,0x3EB2,0x0ED1,0x1EF0
};

static uint16_t dm_crc16(const uint8_t *data, size_t len) {
    uint16_t crc=0xFFFF;
    for(size_t i=0;i<len;i++){uint8_t idx=((crc>>8)^data[i])&0xFF;crc=((crc<<1)^CRC16_TABLE[idx])&0xFFFF;}
    return crc;
}

static void euler_to_quat(float roll,float pitch,float yaw,float &qw,float &qx,float &qy,float &qz){
    float cy=cos(yaw*0.5f),sy=sin(yaw*0.5f),cp=cos(pitch*0.5f),sp=sin(pitch*0.5f),cr=cos(roll*0.5f),sr=sin(roll*0.5f);
    qw=cr*cp*cy+sr*sp*sy;qx=sr*cp*cy-cr*sp*sy;qy=cr*sp*cy+sr*cp*sy;qz=cr*cp*sy-sr*sp*cy;
}

// ============================================================================
// Constructor / Destructor
// ============================================================================
RL_Real::RL_Real()
{
    this->robot_name="dog2";
    this->ang_vel_axis="body";
    this->imu_device_="/dev/ttyACM0";
    this->imu_baud_=921600;
    this->imu_fd_=-1;
    this->imu_rpy_={0,0,0};this->imu_quat_={1,0,0,0};this->imu_gyro_={0,0,0};this->imu_acc_={0,0,0};
    this->imu_buf_.reserve(4096);
    this->ReadYaml(this->robot_name,"base.yaml");
    int n=this->params.Get<int>("num_of_dofs");
    this->motor_pos_.resize(n,0);this->motor_vel_.resize(n,0);this->motor_tau_.resize(n,0);

    if(FSMManager::GetInstance().IsTypeSupported(this->robot_name)){
        auto p=FSMManager::GetInstance().CreateFSM(this->robot_name,this);
        if(p)this->fsm=*p;
    }else{std::cout<<LOGGER::ERROR<<"[FSM] No FSM for "<<this->robot_name<<std::endl;}

    // Init IMU serial (non-fatal if fails)
    if(!this->IMUInit(this->imu_device_,this->imu_baud_))
        std::cout<<LOGGER::WARNING<<"IMU not available on "<<this->imu_device_<<std::endl;

    this->InitJointNum(n);this->InitOutputs();this->InitControl();
    this->loop_keyboard=std::make_shared<LoopFunc>("loop_keyboard",0.05,std::bind(&RL_Real::KeyboardInterface,this));
    this->loop_control=std::make_shared<LoopFunc>("loop_control",this->params.Get<float>("dt"),std::bind(&RL_Real::RobotControl,this));
    this->loop_rl=std::make_shared<LoopFunc>("loop_rl",this->params.Get<float>("dt")*this->params.Get<int>("decimation"),std::bind(&RL_Real::RunModel,this));
    if(this->imu_fd_>=0)this->loop_imu=std::make_shared<LoopFunc>("loop_imu",0.005,std::bind(&RL_Real::ReadIMUSerial,this));
    this->loop_keyboard->start();this->loop_control->start();this->loop_rl->start();
    if(this->imu_fd_>=0)this->loop_imu->start();
    std::cout<<LOGGER::INFO<<"rl_real_dog2 init OK (ROS2 motors + serial IMU)"<<std::endl;
}

RL_Real::~RL_Real(){
    this->loop_keyboard->shutdown();this->loop_control->shutdown();this->loop_rl->shutdown();
    if(this->imu_fd_>=0){this->loop_imu->shutdown();close(this->imu_fd_);}
    std::cout<<LOGGER::INFO<<"rl_real_dog2 exit"<<std::endl;
}

// ============================================================================
// ROS2 Motor Callback
// ============================================================================
void RL_Real::MotorStateCallback(const motor_ros::msg::State::SharedPtr msg){
    std::lock_guard<std::mutex> lock(this->motor_mutex_);
    int n=std::min((int)msg->pos.size(),this->params.Get<int>("num_of_dofs"));
    for(int i=0;i<n;i++){
        this->motor_pos_[i]=msg->pos[i];
        this->motor_vel_[i]=msg->vel[i];
        this->motor_tau_[i]=msg->tau[i];
    }
}

// ============================================================================
// RL Interface
// ============================================================================
void RL_Real::GetState(RobotState<float>*state){
    this->GetJoystick();
    {
        std::lock_guard<std::mutex> lock(this->motor_mutex_);
        int n=this->params.Get<int>("num_of_dofs");
        for(int i=0;i<n;++i){
            state->motor_state.q[i]=this->motor_pos_[i];
            state->motor_state.dq[i]=this->motor_vel_[i];
            state->motor_state.tau_est[i]=this->motor_tau_[i];
        }
    }
    {
        std::lock_guard<std::mutex> lock(this->imu_mutex_);
        state->imu.quaternion[0]=this->imu_quat_[0];
        state->imu.quaternion[1]=this->imu_quat_[1];
        state->imu.quaternion[2]=this->imu_quat_[2];
        state->imu.quaternion[3]=this->imu_quat_[3];
        for(int i=0;i<3;++i){
            state->imu.gyroscope[i]=this->imu_gyro_[i];
            state->imu.accelerometer[i]=this->imu_acc_[i];
        }
    }
}

void RL_Real::SetCommand(const RobotCommand<float>*command){
    if(!this->motor_cmd_pub_)return;  // not initialized yet
    auto msg=motor_ros::msg::Command();
    int n=this->params.Get<int>("num_of_dofs");
    for(int i=0;i<n;++i){
        msg.pos.push_back(command->motor_command.q[i]);
        msg.vel.push_back(command->motor_command.dq[i]);
        msg.tau.push_back(command->motor_command.tau[i]);
        msg.kp.push_back(command->motor_command.kp[i]);
        msg.kd.push_back(command->motor_command.kd[i]);
    }
    this->motor_cmd_pub_->publish(msg);
}

std::vector<float> RL_Real::Forward(){
    std::unique_lock<std::mutex> lock(this->model_mutex,std::try_to_lock);
    if(!lock.owns_lock()){return this->obs.actions;}
    std::vector<float> obs=this->ComputeObservation();
    std::vector<float> actions;
    if(!this->params.Get<std::vector<int>>("observations_history").empty()){
        this->history_obs_buf.insert(obs);
        this->history_obs=this->history_obs_buf.get_obs_vec(this->params.Get<std::vector<int>>("observations_history"));
        actions=this->model->forward({this->history_obs});
    }else{actions=this->model->forward({obs});}
    auto lo=this->params.Get<std::vector<float>>("clip_actions_lower");
    auto hi=this->params.Get<std::vector<float>>("clip_actions_upper");
    return (!lo.empty()&&!hi.empty())?clamp(actions,lo,hi):actions;
}

void RL_Real::RunModel(){
    if(!this->rl_init_done)return;
    this->motiontime++;this->episode_length_buf++;
    this->obs.ang_vel=this->robot_state.imu.gyroscope;
    this->obs.commands={this->control.x,this->control.y,this->control.yaw};
    this->obs.base_quat=this->robot_state.imu.quaternion;
    this->obs.dof_pos=this->robot_state.motor_state.q;
    this->obs.dof_vel=this->robot_state.motor_state.dq;
    this->obs.actions=this->Forward();
    this->ComputeOutput(this->obs.actions,this->output_dof_pos,this->output_dof_vel,this->output_dof_tau);
    if(!this->output_dof_pos.empty())this->output_dof_pos_queue.push(this->output_dof_pos);
    if(!this->output_dof_vel.empty())this->output_dof_vel_queue.push(this->output_dof_vel);
    if(!this->output_dof_tau.empty())this->output_dof_tau_queue.push(this->output_dof_tau);
#ifdef CSV_LOGGER
    this->CSVLogger(this->output_dof_tau,this->robot_state.motor_state.tau_est,this->obs.dof_pos,this->output_dof_pos,this->obs.dof_vel);
    this->CSVLoggerObs();
#endif
}

void RL_Real::RobotControl(){
    this->GetState(&this->robot_state);
    this->StateController(&this->robot_state,&this->robot_command);
    this->control.ClearInput();
    this->SetCommand(&this->robot_command);
}

// ============================================================================
// IMU (DM-IMU-L1, USB serial, 921600 bps)
// ============================================================================
bool RL_Real::IMUInit(const std::string &device,int baud){
    this->imu_fd_=open(device.c_str(),O_RDWR|O_NOCTTY|O_NONBLOCK);
    if(this->imu_fd_<0){std::cout<<LOGGER::WARNING<<"Cannot open "<<device<<": "<<strerror(errno)<<std::endl;return false;}
    struct termios tty;memset(&tty,0,sizeof(tty));tcgetattr(this->imu_fd_,&tty);
    speed_t sp;switch(baud){case 921600:sp=B921600;break;case 115200:sp=B115200;break;default:close(this->imu_fd_);return false;}
    cfsetospeed(&tty,sp);cfsetispeed(&tty,sp);
    tty.c_cflag&=~PARENB;tty.c_cflag&=~CSTOPB;tty.c_cflag&=~CSIZE;tty.c_cflag|=CS8;tty.c_cflag&=~CRTSCTS;tty.c_cflag|=CREAD|CLOCAL;
    tty.c_lflag&=~(ICANON|ECHO|ECHOE|ISIG);tty.c_iflag&=~(IXON|IXOFF|IXANY|ICRNL|INLCR);tty.c_oflag&=~OPOST;
    tty.c_cc[VMIN]=0;tty.c_cc[VTIME]=1;tcsetattr(this->imu_fd_,TCSANOW,&tty);
    return true;
}

void RL_Real::ReadIMUSerial(){
    if(this->imu_fd_<0)return;
    uint8_t tmp[1024];int n=read(this->imu_fd_,tmp,sizeof(tmp));
    if(n>0){size_t old=this->imu_buf_.size();this->imu_buf_.resize(old+n);memcpy(this->imu_buf_.data()+old,tmp,n);}
    const uint8_t H=0x55,A=0xAA,T=0x0A;int i=0;
    while(i+19<=(int)this->imu_buf_.size()){
        while(i+1<(int)this->imu_buf_.size()&&!(this->imu_buf_[i]==H&&this->imu_buf_[i+1]==A))i++;
        if(i+19>(int)this->imu_buf_.size())break;
        if(this->imu_buf_[i+18]!=T){i++;continue;}
        uint8_t rid=this->imu_buf_[i+3];if(rid<1||rid>3){i++;continue;}
        if(dm_crc16(this->imu_buf_.data()+i,16)!=(this->imu_buf_[i+16]|(this->imu_buf_[i+17]<<8))){i++;continue;}
        float f1,f2,f3;memcpy(&f1,this->imu_buf_.data()+i+4,4);memcpy(&f2,this->imu_buf_.data()+i+8,4);memcpy(&f3,this->imu_buf_.data()+i+12,4);
        {std::lock_guard<std::mutex> lock(this->imu_mutex_);
         switch(rid){case 1:imu_acc_[0]=f1;imu_acc_[1]=f2;imu_acc_[2]=f3;break;
                     case 2:imu_gyro_[0]=f1;imu_gyro_[1]=f2;imu_gyro_[2]=f3;break;
                     case 3:imu_rpy_[0]=f1;imu_rpy_[1]=f2;imu_rpy_[2]=f3;break;}}
        i+=19;
    }
    if(i>0&&i<(int)this->imu_buf_.size())this->imu_buf_.erase(this->imu_buf_.begin(),this->imu_buf_.begin()+i);
    else if(i>=(int)this->imu_buf_.size())this->imu_buf_.clear();
    {std::lock_guard<std::mutex> lock(this->imu_mutex_);
     float r=imu_rpy_[0]*M_PI/180.0f,p=imu_rpy_[1]*M_PI/180.0f,y=imu_rpy_[2]*M_PI/180.0f;
     euler_to_quat(r,p,y,imu_quat_[0],imu_quat_[1],imu_quat_[2],imu_quat_[3]);}
}

// ============================================================================
// Joystick (Linux /dev/input/js0)
// ============================================================================
void RL_Real::SetupJoystick(const std::string &device,int bits){
    this->sys_js_=std::make_unique<Joystick>(device);
    if(!this->sys_js_->isFound()){std::cout<<LOGGER::WARNING<<"No joystick at "<<device<<std::endl;return;}
    this->sys_js_max_value_=(1<<(bits-1));
}
void RL_Real::GetJoystick(){
    if(!this->sys_js_)return;
    for(int i=0;i<20;++i){this->sys_js_button_[i].on_press=false;this->sys_js_button_[i].on_release=false;}
    while(this->sys_js_->sample(&this->sys_js_event_)){
        if(this->sys_js_event_.isButton()){int num=this->sys_js_event_.number;if(num<20)this->sys_js_button_[num].update(this->sys_js_event_.value);}
        else if(this->sys_js_event_.isAxis()){int num=this->sys_js_event_.number;if(num>=10)continue;
            double n=double(this->sys_js_event_.value)/this->sys_js_max_value_;
            this->sys_js_axis_[num]=(std::abs(n)<this->axis_deadzone_)?0:this->sys_js_event_.value;}
    }
    if(this->sys_js_button_[0].on_press)this->control.SetGamepad(Input::Gamepad::A);
    if(this->sys_js_button_[1].on_press)this->control.SetGamepad(Input::Gamepad::B);
    if(this->sys_js_button_[2].on_press)this->control.SetGamepad(Input::Gamepad::X);
    if(this->sys_js_button_[3].on_press)this->control.SetGamepad(Input::Gamepad::Y);
    if(this->sys_js_button_[4].on_press)this->control.SetGamepad(Input::Gamepad::LB);
    if(this->sys_js_button_[5].on_press)this->control.SetGamepad(Input::Gamepad::RB);
    if(this->sys_js_axis_[7]<0)this->control.SetGamepad(Input::Gamepad::DPadUp);
    if(this->sys_js_axis_[7]>0)this->control.SetGamepad(Input::Gamepad::DPadDown);
    if(this->sys_js_axis_[6]>0)this->control.SetGamepad(Input::Gamepad::DPadLeft);
    if(this->sys_js_axis_[6]<0)this->control.SetGamepad(Input::Gamepad::DPadRight);
    if(this->sys_js_button_[4].pressed&&this->sys_js_button_[0].on_press)this->control.SetGamepad(Input::Gamepad::LB_A);
    if(this->sys_js_button_[4].pressed&&this->sys_js_button_[1].on_press)this->control.SetGamepad(Input::Gamepad::LB_B);
    if(this->sys_js_button_[4].pressed&&this->sys_js_button_[2].on_press)this->control.SetGamepad(Input::Gamepad::LB_X);
    float ly=-float(this->sys_js_axis_[1])/float(this->sys_js_max_value_);
    float lx=-float(this->sys_js_axis_[0])/float(this->sys_js_max_value_);
    float rx=-float(this->sys_js_axis_[3])/float(this->sys_js_max_value_);
    if(std::abs(ly)>this->axis_deadzone_||std::abs(lx)>this->axis_deadzone_||std::abs(rx)>this->axis_deadzone_){
        this->control.x=ly;this->control.y=lx;this->control.yaw=rx;this->sys_js_active_=true;
    }else if(this->sys_js_active_){this->control.x=0;this->control.y=0;this->control.yaw=0;this->sys_js_active_=false;}
}

// ============================================================================
// Debug CSV
// ============================================================================
#ifdef CSV_LOGGER
void RL_Real::CSVLoggerObs(){
    int n=this->params.Get<int>("num_of_dofs");
    auto dp=this->params.Get<std::vector<float>>("default_dof_pos");
    std::ofstream f(this->csv_obs_filename_,std::ios_base::app);
    f<<this->episode_length_buf<<",";
    f<<this->obs.base_quat[0]<<","<<this->obs.base_quat[1]<<","<<this->obs.base_quat[2]<<","<<this->obs.base_quat[3]<<",";
    f<<this->obs.ang_vel[0]<<","<<this->obs.ang_vel[1]<<","<<this->obs.ang_vel[2]<<",";
    f<<this->imu_acc_[0]<<","<<this->imu_acc_[1]<<","<<this->imu_acc_[2]<<",";
    f<<this->obs.commands[0]<<","<<this->obs.commands[1]<<","<<this->obs.commands[2]<<",";
    auto gv=QuatRotateInverse(this->obs.base_quat,{0.0f,0.0f,-1.0f});
    f<<gv[0]<<","<<gv[1]<<","<<gv[2]<<",";
    for(int i=0;i<n;i++)f<<this->obs.dof_pos[i]<<",";
    for(int i=0;i<n;i++)f<<this->obs.dof_vel[i]<<",";
    for(int i=0;i<n;i++)f<<(this->obs.dof_pos[i]-dp[i])<<",";
    for(int i=0;i<n;i++)f<<this->obs.actions[i]<<",";
    for(int i=0;i<n;i++){f<<this->output_dof_pos[i];if(i<n-1)f<<",";}
    f<<std::endl;
}
#endif

// ============================================================================
// main
// ============================================================================
volatile sig_atomic_t g_shutdown_requested=0;
void signalHandler(int s){
    std::cout<<LOGGER::INFO<<"Signal "<<s<<", shutting down..."<<std::endl;
    g_shutdown_requested=1;
    rclcpp::shutdown();
}

int main(int argc,char**argv){
    rclcpp::init(argc,argv);
    signal(SIGINT,signalHandler);

    auto node=std::make_shared<rclcpp::Node>("rl_real_dog2");

    // Create RL_Real (no CAN args needed - motors via ROS2 topics)
    auto rl=std::make_shared<RL_Real>();
    rl->ros2_node=node;

    // Motor state subscriber
    rl->motor_state_sub_=node->create_subscription<motor_ros::msg::State>(
        "/dm_states",10,
        [rl](const motor_ros::msg::State::SharedPtr msg){rl->MotorStateCallback(msg);});

    // Motor command publisher
    rl->motor_cmd_pub_=node->create_publisher<motor_ros::msg::Command>("/dm_cmd",10);

    // Joystick
    rl->SetupJoystick("/dev/input/js0",16);

#ifdef CSV_LOGGER
    rl->CSVInit(rl->robot_name);
    rl->csv_obs_filename_=rl->csv_filename;
    size_t d=rl->csv_obs_filename_.rfind('.');
    if(d!=std::string::npos)rl->csv_obs_filename_.insert(d,"_obs");
    else rl->csv_obs_filename_+="_obs";
    {std::ofstream f(rl->csv_obs_filename_);
     f<<"step,imu_qw,imu_qx,imu_qy,imu_qz,gyro_x,gyro_y,gyro_z,acc_x,acc_y,acc_z,cmd_x,cmd_y,cmd_yaw,gravity_x,gravity_y,gravity_z,";
     int n=rl->params.Get<int>("num_of_dofs");
     for(int i=0;i<n;i++)f<<"dof_pos_"<<i<<",";
     for(int i=0;i<n;i++)f<<"dof_vel_"<<i<<",";
     for(int i=0;i<n;i++)f<<"dof_pos_rel_"<<i<<",";
     for(int i=0;i<n;i++)f<<"action_raw_"<<i<<",";
     for(int i=0;i<n;i++){f<<"target_pos_"<<i;if(i<n-1)f<<",";}
     f<<std::endl;}
#endif

    rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(),4);
    exec.add_node(node);
    while(rclcpp::ok()&&!g_shutdown_requested){exec.spin_some();usleep(10000);}

    rclcpp::shutdown();
    return 0;
}
