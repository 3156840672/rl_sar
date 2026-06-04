/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/
#include "FSM/State_Rl.h"
#include <cmath>
#include <algorithm>
#include <cstring>

#ifdef RL_MODE_LOMO
namespace {

// 便于单点对照修改
constexpr float kLomoScaleLinVel_x = 2.0f;
constexpr float kLomoScaleLinVel_y = 2.0f;
constexpr float kLomoScaleAngVel = 0.25f;
constexpr float kLomoScaleDofPos = 1.0f;
constexpr float kLomoScaleDofVel = 0.05f;
constexpr float kLomoActionsScale = 0.25f;
constexpr float kLomoWheelActionMul = 40.0f;
constexpr int kLomoWheelIds[4] = {3, 7, 11, 15};
constexpr int kLomoHipIds[4] = {0, 4, 8, 12};
constexpr float kLomoHipReduction = 0.5f;
constexpr int kLomoModeA = 0;
constexpr int kLomoModeB = 1;
constexpr int kLomoModeC = 2;

constexpr int kLomoSwitchBlendStepsAB = 30;

constexpr int kLomoMorphStepsToC = 160;
constexpr int kLomoMorphStepsFromC = 160;

constexpr float kLomoMorphFromCWheelPolicyRampPow = 3.0f;
constexpr float kLomoMorphFromCWheelDqAbsMax = 6.0f;

constexpr float kLomoMorphToCWheelPolicyRampPow = 2.0f;
constexpr float kLomoMorphToCWheelDqAbsMax = 15.0f;

constexpr float kLomoMorphFromCLegPolicyStartProgress = 0.80f;
constexpr float kLomoMorphFromCCalfPolicyStartProgress = 0.92f;
constexpr float kLomoDefaultDofPosA[16] = {
    -0.f, 0.8f, -1.5f, 0.0f,
    0.f, 0.8f, -1.5f, 0.0f,
    -0.f, 1.0f, -1.5f, 0.0f,
    0.f, 1.0f, -1.5f, 0.0f};
// constexpr float kLomoDefaultDofPosA[16] = {
//     -0.1f, 0.8f, -1.6f, 0.0f,
//     0.1f, 0.8f, -1.6f, 0.0f,
//     -0.1f, 0.80f, -1.6f, 0.0f,
//     0.1f, 0.80f, -1.6f, 0.0f};
// Mode B can be customized independently for deployment.
constexpr float kLomoDefaultDofPosB[16] = {
    -0.1f, 0.8f, -1.5f, 0.0f,
    0.1f, 0.8f, -1.5f, 0.0f,
    -0.1f, 1.0f, -1.5f, 0.0f,
    0.1f, 1.0f, -1.5f, 0.0f};
// Mode C is switched by Y key.
constexpr float kLomoDefaultDofPosC[16] = {
    0.f, 0.8f, -1.5f, 0.0f,
    -0.f, 0.8f, -1.5f, 0.0f,
    0.f, 1.0f, -1.5f, 0.0f,
    -0.f, 1.0f, -1.5f, 0.0f};
// C 策略在实机上的稳态关节（与 default 训练名义值可不一致；用于形态过渡终点）
constexpr float kLomoSettlePoseC[16] = {
    0.2f, 1.65f, -2.4f, 0.0f,
    -0.2f, 1.65f, -2.4f, 0.0f,
    0.2f, 1.6f, -2.4f, 0.0f,
    -0.2f, 1.6f, -2.4f, 0.0f};
static const char* kLomoModelPathA = "/home/toe/ros2-ws/src/try_wheel/lomo/legged.mnn";
static const char* kLomoModelPathB = "/home/toe/ros2-ws/src/try_wheel/lomo_a/legged.mnn";
static const char* kLomoModelPathC = "/home/toe/ros2-ws/src/try_wheel/lomo_b/legged.mnn";

static inline float clampf(float v, float lo, float hi) {
    return std::max(lo, std::min(hi, v));
}
static inline float smoothstep01(float t) {
    t = clampf(t, 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}
static inline float powf_pos(float base, float exp) {
    float r = 1.0f;
    int n = static_cast<int>(exp + 0.5f);
    for (int k = 0; k < n; ++k) {
        r *= base;
    }
    return r;
}
}  // namespace
#endif

State_Rl::State_Rl(CtrlComponents *ctrlComp)
             :FSMState(ctrlComp, FSMStateName::Rl, " rl model"){
#if defined(RL_MODE_LOMO) && defined(COMPILE_WITH_REAL_ROBOT)
    lomo_node_ = std::make_shared<rclcpp::Node>("lomo_mode_listener");
    lomo_mode_sub_ = lomo_node_->create_subscription<std_msgs::msg::Int32>(
        "/lomo_mode_cmd", 1,
        std::bind(&State_Rl::lomoModeCmdCallback, this, std::placeholders::_1));
#endif
}

#if defined(RL_MODE_LOMO) && defined(COMPILE_WITH_REAL_ROBOT)
void State_Rl::lomoModeCmdCallback(const std_msgs::msg::Int32::SharedPtr msg)
{
    lomo_pending_mode_.store(msg->data);
}
#endif

void State_Rl::enter(){
    for(int i=0; i<4; i++){
        if(_ctrlComp->ctrlPlatform == CtrlPlatform::Mujoco){
            _lowCmd->setSimrlGain(i);
            _lowCmd->setZeroTau(i);
            gear_ratio=1;
        }
        else if(_ctrlComp->ctrlPlatform == CtrlPlatform::REALROBOT){
            
            // _lowCmd->setZeroGain(i);

            _lowCmd->setRealrlGain(i);
            gear_ratio=9.1;
        }
    }
    time_rl=0;
    sin_counter = 0.0;
    output_angle_c = (_lowState->motorState[2].q ) * (180/PI);

#ifdef RL_MODE_LOMO
    memset(lomo_obs_step, 0, sizeof(lomo_obs_step));
    memset(lomo_obs_history_a, 0, sizeof(lomo_obs_history_a));
    memset(lomo_obs_history_b, 0, sizeof(lomo_obs_history_b));
    memset(lomo_obs_history_c, 0, sizeof(lomo_obs_history_c));
    memset(lomo_policy_input, 0, sizeof(lomo_policy_input));
    memset(action_cmd_lomo, 0, sizeof(action_cmd_lomo));
    memset(last_action_cmd_lomo_a, 0, sizeof(last_action_cmd_lomo_a));
    memset(last_action_cmd_lomo_b, 0, sizeof(last_action_cmd_lomo_b));
    memset(last_action_cmd_lomo_c, 0, sizeof(last_action_cmd_lomo_c));
    memset(lomo_prev_q_cmd, 0, sizeof(lomo_prev_q_cmd));
    memset(lomo_prev_dq_cmd, 0, sizeof(lomo_prev_dq_cmd));
    lomo_history_inited_a = false;
    lomo_history_inited_b = false;
    lomo_history_inited_c = false;
    lomo_mode = kLomoModeA;
    lomo_switch_key_latched = false;
    lomo_switch_blend_count = 0;
    lomo_switch_blend_total = 0;
    lomo_morph_remaining = 0;
    lomo_morph_total = 0;
    lomo_morph_to_c = false;
    lomo_auto_mode_ = false;
    lomo_pending_mode_.store(-1);

#else
    memset(obs_legged,0,sizeof(float)*N_proprio_legged);
    memset(encoder_input_legged,0,sizeof(float)*Num_observations_legged);
    // memset(encoder_output_legged,0,sizeof(float)*Num_encoder_legged);
    memset(obs_history_legged,0,sizeof(float)*(History_len_legged*N_proprio_legged));
    memset(action_cmd_legged,0,sizeof(float)*Num_dof);
    memset(last_action_cmd_legged,0,sizeof(float)*Num_dof);
#endif
}

void State_Rl::run(){
    speed_limit();
    // test_motor();
    // change_walk = true;
#ifdef RL_MODE_LOMO
    int next_mode = lomo_mode;
    bool key_a = ((int)_lowState->userValue.a == 1);
    bool key_b = ((int)_lowState->userValue.b == 1);
    bool key_x = ((int)_lowState->userValue.x == 1);
    bool key_y = ((int)_lowState->userValue.y == 1);
    if (!key_a && !key_b && !key_x && !key_y) {
        lomo_switch_key_latched = false;
    } else if (!lomo_switch_key_latched) {
        if (key_a) {
            next_mode = kLomoModeA;
            lomo_auto_mode_ = false;
        } else if (key_b) {
            lomo_auto_mode_ = !lomo_auto_mode_;
        } else if (key_x) {
            next_mode = kLomoModeB;
        } else if (key_y) {
            next_mode = kLomoModeC;
        }
        lomo_switch_key_latched = true;
    }

    // 自动模式下接收 /lomo_mode_cmd 话题的模式指令
    int pending = lomo_pending_mode_.exchange(-1);
    if (pending >= 0 && pending != lomo_mode && lomo_auto_mode_) {
        next_mode = pending;
    }

    if (next_mode != lomo_mode) {
        const int prev_mode = lomo_mode;
        lomo_mode = next_mode;
        for (int i = 0; i < Num_dof; ++i) {
            lomo_q_at_trans[i] = _lowState->motorState[i].q;
            lomo_dq_at_trans[i] = _lowState->motorState[i].dq;
            lomo_prev_q_cmd[i] = _lowCmd->motorCmd[i].q;
            lomo_prev_dq_cmd[i] = _lowCmd->motorCmd[i].dq;
        }
        const bool involves_c = (prev_mode == kLomoModeC || next_mode == kLomoModeC);
        if (involves_c) {
            lomo_morph_to_c = (next_mode == kLomoModeC);
            lomo_morph_total = lomo_morph_to_c ? kLomoMorphStepsToC : kLomoMorphStepsFromC;
            lomo_morph_remaining = lomo_morph_total;
            lomo_switch_blend_count = 0;
            lomo_switch_blend_total = 0;
        } else {
            lomo_morph_remaining = 0;
            lomo_morph_total = 0;
            lomo_morph_to_c = false;
            lomo_switch_blend_total = kLomoSwitchBlendStepsAB;
            lomo_switch_blend_count = lomo_switch_blend_total;
        }
        // 重置观测与 last_action
        if (lomo_mode == kLomoModeA) {
            lomo_history_inited_a = false;
            memset(lomo_obs_history_a, 0, sizeof(lomo_obs_history_a));
            memset(last_action_cmd_lomo_a, 0, sizeof(last_action_cmd_lomo_a));
        } else if (lomo_mode == kLomoModeB) {
            lomo_history_inited_b = false;
            memset(lomo_obs_history_b, 0, sizeof(lomo_obs_history_b));
            memset(last_action_cmd_lomo_b, 0, sizeof(last_action_cmd_lomo_b));
        } else if (lomo_mode == kLomoModeC) {
            lomo_history_inited_c = false;
            memset(lomo_obs_history_c, 0, sizeof(lomo_obs_history_c));
            memset(last_action_cmd_lomo_c, 0, sizeof(last_action_cmd_lomo_c));
        }
    }
    stateMachine_lomo();
    mnnInference_lomo();
#elif defined(RL_MODE_JJP)
    if (0)
    {
        stateMachine_legged();
        mnnInference_legged();
    }
    else if(1){
        stateMachine_qua();
        mnnInference_qua();
    }
#endif
}

void State_Rl::exit(){
    _ctrlComp->ioInter->zeroCmdPanel();
}

FSMStateName State_Rl::checkChange(){
    if(_lowState->userCmd == UserCommand::FIXED){
        return FSMStateName::FIXEDSTAND;
    }
    else if(_lowState->userCmd == UserCommand::PASS){
        return FSMStateName::PASSIVE;
    }
    else{
        return FSMStateName::Rl;
    }
}

#ifdef RL_MODE_JJP
void State_Rl::stateMachine_legged(){
    if (rlptr == nullptr)
    {
      std::string mobModelPath = "../policy.mnn";
      rlptr = std::make_shared<rl_Inference>(mobModelPath);
      rlptr->initBuffer();
    }
    rlptr->resetNode();
    // if (adaptationNetPtr == nullptr)
    // {
    //   std::string mobModelPath = "../encoder_z_input.mnn";
    //   adaptationNetPtr = std::make_shared<rl_Inference>(mobModelPath);
    //   adaptationNetPtr->initBuffer();
    // }
}

void State_Rl::mnnInference_legged()
{
    Eigen::Vector4d q(_lowState->imu.quaternion[1],_lowState->imu.quaternion[2],_lowState->imu.quaternion[3],_lowState->imu.quaternion[0]);
    Eigen::Vector3d v(0.0,0.0,-1.0); 
    Eigen::Vector3d line_v(_lowState->imu.line[0],_lowState->imu.line[1],_lowState->imu.line[2]);
    Eigen::Vector3d proj_gravity_eigen = quat_rotate_inverse(q, v);
    Eigen::Vector3d base_line= quat_rotate_inverse(q, line_v);
    proj_gravity[0] = proj_gravity_eigen(0);
    proj_gravity[1] = proj_gravity_eigen(1);
    proj_gravity[2] = proj_gravity_eigen(2);
    for (size_t i = 0; i < 3; i++)
    {
        obs_legged[i] =_lowState->imu.gyroscope[i] *obs_scales_ang_vel;
    }
    
    for (size_t i = 0; i < 3; i++)
    {
        obs_legged[i+3] = proj_gravity[i];
    }
    obs_legged[6] = -_userValue.ly;
    obs_legged[7] = -_userValue.lx;
    obs_legged[8] = -_userValue.rx;
    for (size_t i = 0; i < 4; i++)
    {
        _lowState->motorState[i+12].q =0;
    }
    for (size_t i = 0; i < 16; i++)
    {
        obs_legged[9+i] = (_lowState->motorState[i].q-default_dof_pos[i]) *obs_scales_dof_pos;
        obs_legged[25+i] = _lowState->motorState[i].dq * obs_scales_dof_vel;
        obs_legged[41+i] = last_action_cmd_legged[i];
    }

    rlptr->advanceNNsync_Walk(obs_legged,action_cmd_legged);


    // 
    for (size_t i = 0; i < 16; i++)
    {
        if (action_cmd_legged[i]>10)action_cmd_legged[i]=10;
        if (action_cmd_legged[i]<-10)action_cmd_legged[i]=10;
    }
    
    for (size_t i = 0; i < 16; i++)
    {
        last_action_cmd_legged[i]=action_cmd_legged[i];
    }
    float action_flt[16];
    for (size_t i = 0; i < 16; i++)
    {
        action_flt[i]=action_cmd_legged[i];
    }

    for (size_t i = 0; i < 4; i++)
    {
        action_flt[i*3]*=0.5;
        action_flt[i+12]*=20;
    }


    for (size_t i = 0; i < 12; i++)
    {
        _lowCmd->motorCmd[i].q = action_flt[i]*0.25+ default_dof_pos[i];
        _lowCmd->motorCmd[i].dq = 0;
    }
    for (size_t i = 0; i < 4; i++)
    {
        _lowCmd->motorCmd[12+i].q = 0;
        _lowCmd->motorCmd[12+i].dq = action_flt[12+i]*0.25;
    }

}



void State_Rl::stateMachine_qua()
{

    std::string legged_str="../legged_qua.mnn"; 
    std::string encoder_str="../encoder_z_input_qua.mnn"; 
    if (rlptr == nullptr)
    {
        std::string mobModelPath = legged_str;
        rlptr = std::make_shared<rl_Inference>(mobModelPath);
        rlptr->initBuffer();
    }
    rlptr->resetNode();
    if (adaptationNetPtr == nullptr)
    {
      std::string mobModelPath = encoder_str;
      adaptationNetPtr = std::make_shared<rl_Inference>(mobModelPath);
      adaptationNetPtr->initBuffer();
    }
    // Change_type();
}

void State_Rl::mnnInference_qua()
{


    Eigen::Vector4d q(_lowState->imu.quaternion[1],_lowState->imu.quaternion[2],_lowState->imu.quaternion[3],_lowState->imu.quaternion[0]);
    Eigen::Vector3d v(0.0,0.0,-1.0); 
    Eigen::Vector3d line_v(_lowState->imu.line[0],_lowState->imu.line[1],_lowState->imu.line[2]);
    Eigen::Vector3d proj_gravity_eigen = quat_rotate_inverse(q, v);
    Eigen::Vector3d base_line= quat_rotate_inverse(q, line_v);
    proj_gravity[0] = proj_gravity_eigen(0);
    proj_gravity[1] = proj_gravity_eigen(1);
    proj_gravity[2] = proj_gravity_eigen(2);
    Eigen::Vector3d ang_v(_lowState->imu.gyroscope[0],_lowState->imu.gyroscope[1],_lowState->imu.gyroscope[2]);
    
    Eigen::Vector3d base_ang= quat_rotate_inverse(q, ang_v);


    
    for (size_t i = 0; i < 3; i++)
    {
        obs_qua[i] =_lowState->imu.gyroscope[i]*obs_scales_ang_vel;

    }
    
    for (size_t i = 0; i < 3; i++)
    {

        obs_qua[i+3] = proj_gravity[i];
    }
    obs_qua[6] = -(_userValue.ly)*2*0.4;
    obs_qua[7] = -_userValue.lx*2*0.4;
    obs_qua[8] = -_userValue.rx*0.25*0.4;

    for (size_t i = 0; i < 4; i++)
    {
        _lowState->motorState[i*4+3].q =0;
    }
    for (size_t i = 0; i < 16; i++)
    {
        obs_qua[9+i] = (_lowState->motorState[i].q-default_dof_pos[i]) *obs_scales_dof_pos;
        obs_qua[25+i] = _lowState->motorState[i].dq * obs_scales_dof_vel;
        obs_qua[41+i] = last_action_cmd_qua[i];
    }
    for (size_t i = 0; i <  (History_len_qua - 1)*N_proprio_qua; i++)
    {
        obs_history_qua[i]  = obs_history_qua[i+N_proprio_qua];
    }
    for (size_t i = 0; i <  N_proprio_qua; i++)
    {
        obs_history_qua[i+(History_len_qua - 1)*N_proprio_qua]  = obs_qua[i];
    }
  
    adaptationNetPtr->advanceNNsync_Walk(obs_history_qua,encoder_output_qua);
    normalize_l2_inplace(encoder_output_qua,32);
    for (size_t i = 0; i < N_proprio_qua; i++)
    {
        policy_input_qua[i] = obs_qua[i];
    }

    for (size_t i = 0; i < Num_encoder_qua; i++)
    {
        policy_input_qua[i+N_proprio_qua] =encoder_output_qua[i];

    }

    rlptr->advanceNNsync_Walk(policy_input_qua,action_cmd_qua);
    for (size_t i = 0; i < 16; i++)
    {
        if (action_cmd_qua[i]>10)action_cmd_qua[i]=10;
        if (action_cmd_qua[i]<-10)action_cmd_qua[i]=-10;
    }
    for (size_t i = 0; i < 16; i++)
    {
        last_action_cmd_qua[i]=action_cmd_qua[i];
    }
    float action_flt[16];
    for (size_t i = 0; i < 16; i++)
    {
        action_flt[i]=action_cmd_qua[i];
    }

    for (size_t i = 0; i < 4; i++)
    {
        action_flt[i*4]*=0.5;
        action_flt[i*4+3]*=40;
    }


    for (size_t i = 0; i < 16; i++)
    {
        _lowCmd->motorCmd[i].q = action_flt[i]*0.25+ default_dof_pos[i];
        _lowCmd->motorCmd[i].dq = 0;
    }
    for (size_t i = 0; i < 4; i++)
    {
        _lowCmd->motorCmd[i*4+3].q = 0;
        _lowCmd->motorCmd[i*4+3].dq = action_flt[i*4+3]*0.25;
    }
}
#endif

#ifdef RL_MODE_LOMO
void State_Rl::stateMachine_lomo() {
    std::shared_ptr<rl_Inference> &active_ptr = (lomo_mode == kLomoModeB)
                                                    ? rlptr_lomo_b
                                                    : (lomo_mode == kLomoModeC)
                                                          ? rlptr_lomo_c
                                                          : rlptr_lomo_a;
    const char* model_path = (lomo_mode == kLomoModeB)
                                 ? kLomoModelPathB
                                 : (lomo_mode == kLomoModeC)
                                       ? kLomoModelPathC
                                       : kLomoModelPathA;
    if (active_ptr == nullptr) {
        std::string path = std::string(model_path);
        active_ptr = std::make_shared<rl_Inference>(path);
        active_ptr->initBuffer();
    }
    active_ptr->resetNode();
}

void State_Rl::mnnInference_lomo() {
    const float* active_default_dof_pos = (lomo_mode == kLomoModeB)
                                              ? kLomoDefaultDofPosB
                                              : (lomo_mode == kLomoModeC)
                                                    ? kLomoDefaultDofPosC
                                                    : kLomoDefaultDofPosA;
    float (*active_obs_history)[LOMO_OBS_DIM] = (lomo_mode == kLomoModeB)
                                                    ? lomo_obs_history_b
                                                    : (lomo_mode == kLomoModeC)
                                                          ? lomo_obs_history_c
                                                          : lomo_obs_history_a;
    float* active_last_action_cmd = (lomo_mode == kLomoModeB)
                                        ? last_action_cmd_lomo_b
                                        : (lomo_mode == kLomoModeC)
                                              ? last_action_cmd_lomo_c
                                              : last_action_cmd_lomo_a;
    bool& active_history_inited = (lomo_mode == kLomoModeB)
                                      ? lomo_history_inited_b
                                      : (lomo_mode == kLomoModeC)
                                            ? lomo_history_inited_c
                                            : lomo_history_inited_a;
    std::shared_ptr<rl_Inference> &active_ptr = (lomo_mode == kLomoModeB)
                                                    ? rlptr_lomo_b
                                                    : (lomo_mode == kLomoModeC)
                                                          ? rlptr_lomo_c
                                                          : rlptr_lomo_a;

    Eigen::Vector4d q(_lowState->imu.quaternion[1], _lowState->imu.quaternion[2],
                      _lowState->imu.quaternion[3], _lowState->imu.quaternion[0]);
    Eigen::Vector3d g_in(0.0, 0.0, -1.0);
    Eigen::Vector3d proj_gravity_eigen = quat_rotate_inverse(q, g_in);
    proj_gravity[0] = static_cast<float>(proj_gravity_eigen(0));
    proj_gravity[1] = static_cast<float>(proj_gravity_eigen(1));
    proj_gravity[2] = static_cast<float>(proj_gravity_eigen(2));

    for (int i = 0; i < 3; ++i) {
        lomo_obs_step[i] = _lowState->imu.gyroscope[i] * kLomoScaleAngVel;
    }
    for (int i = 0; i < 3; ++i) {
        lomo_obs_step[i + 3] = proj_gravity[i];
    }
    
    // 速度观测直接使用 _userValue（已在 speed_limit() 中根据 auto/manual 正确赋值）
    lomo_obs_step[6] = -_userValue.ly * kLomoScaleLinVel_x;
    lomo_obs_step[7] = -_userValue.lx * kLomoScaleLinVel_y; 
    lomo_obs_step[8] = -_userValue.rx * kLomoScaleAngVel*2;

    for (int i = 0; i < 16; ++i) {
        float q_read = _lowState->motorState[i].q;
        bool is_wheel = (i == 3 || i == 7 || i == 11 || i == 15);
        if (is_wheel) {
            q_read = 0.0f;
        }
        lomo_obs_step[9 + i] = (q_read - active_default_dof_pos[i]) * kLomoScaleDofPos;
        lomo_obs_step[25 + i] = _lowState->motorState[i].dq * kLomoScaleDofVel;
        lomo_obs_step[41 + i] = active_last_action_cmd[i];
    }

    for (int i = 0; i < LOMO_OBS_DIM; ++i) {
        lomo_obs_step[i] = clampf(lomo_obs_step[i], -100.0f, 100.0f);
    }

    if (!active_history_inited) {
        for (int r = 0; r < LOMO_HISTORY; ++r) {
            memcpy(active_obs_history[r], lomo_obs_step, sizeof(float) * LOMO_OBS_DIM);
        }
        active_history_inited = true;
    } else {
        for (int r = LOMO_HISTORY - 1; r > 0; --r) {
            memcpy(active_obs_history[r], active_obs_history[r - 1], sizeof(float) * LOMO_OBS_DIM);
        }
        memcpy(active_obs_history[0], lomo_obs_step, sizeof(float) * LOMO_OBS_DIM);
    }

    int idx = 0;
    for (int r = 0; r < LOMO_HISTORY; ++r) {
        memcpy(lomo_policy_input + idx, active_obs_history[r], sizeof(float) * LOMO_OBS_DIM);
        idx += LOMO_OBS_DIM;
    }

    active_ptr->advanceNNsync_Walk(lomo_policy_input, action_cmd_lomo);

    for (int i = 0; i < 16; ++i) {
        if (action_cmd_lomo[i] > 10.0f) action_cmd_lomo[i] = 10.0f;
        if (action_cmd_lomo[i] < -10.0f) action_cmd_lomo[i] = -10.0f;
    }
    for (int i = 0; i < 16; ++i) {
        active_last_action_cmd[i] = action_cmd_lomo[i];
    }

    float action_flt[16];
    for (int i = 0; i < 16; ++i) {
        action_flt[i] = action_cmd_lomo[i];
    }
    for (int hi = 0; hi < 4; ++hi) {
        action_flt[kLomoHipIds[hi]] *= kLomoHipReduction;
    }
    for (int wi = 0; wi < 4; ++wi) {
        action_flt[kLomoWheelIds[wi]] *= kLomoWheelActionMul;
    }

    float q_target[16];
    float dq_target[16];
    for (int i = 0; i < 16; ++i) {
        q_target[i] = action_flt[i] * kLomoActionsScale + active_default_dof_pos[i];
        dq_target[i] = 0.0f;
    }
    for (int leg = 0; leg < 4; ++leg) {
        int w = leg * 4 + 3;
        q_target[w] = 0.0f;
        dq_target[w] = action_flt[w] * kLomoActionsScale;
    }

    // 与目标骨架之间插值并混合
    // A/B→C 轮 dq 仍跟actor，便于过渡中移动。C→A/B：轮 dq 从切换瞬间渐变向策略（避免前冲爆速）
    if (lomo_morph_remaining > 0 && lomo_morph_total > 0) {
        float progress = (lomo_morph_remaining > 1)
                             ? (1.0f - static_cast<float>(lomo_morph_remaining - 1) /
                                        static_cast<float>(lomo_morph_total))
                             : 1.0f;
        float s_pose = smoothstep01(progress);
        const float* goal_pose = lomo_morph_to_c ? kLomoSettlePoseC
                                                 : ((lomo_mode == kLomoModeA) ? kLomoDefaultDofPosA
                                                                              : kLomoDefaultDofPosB);
        const float w_pol = smoothstep01(progress);
        // 趴下略延迟腿位置跟随，减轻高站姿下 C 策略 OOD 与形态插值矛盾 是因为狗太大吗？
        const float w_pol_leg = lomo_morph_to_c ? powf_pos(w_pol, 2.0f) : w_pol;
        const float w_wheel_base = smoothstep01(progress);
        const float w_wheel_from_c =
            powf_pos(w_wheel_base, kLomoMorphFromCWheelPolicyRampPow);
        const float w_wheel_to_c =
            powf_pos(w_wheel_base, kLomoMorphToCWheelPolicyRampPow);
        const float cmd_plane = std::fabs(_userValue.ly) + std::fabs(_userValue.lx);
        const float cmd_scale =
            clampf(0.2f + 0.8f * clampf(cmd_plane, 0.0f, 1.0f), 0.0f, 1.0f);
        const float dq_cap_from_c = kLomoMorphFromCWheelDqAbsMax * cmd_scale;
        const float dq_cap_to_c = kLomoMorphToCWheelDqAbsMax * cmd_scale;

        for (int i = 0; i < 16; ++i) {
            const bool is_wheel = (i == 3 || i == 7 || i == 11 || i == 15);
            if (is_wheel) {
                _lowCmd->motorCmd[i].q = 0.0f;
                if (lomo_morph_to_c) {
                    float dq_blend = lomo_dq_at_trans[i] * (1.0f - w_wheel_to_c) +
                                     dq_target[i] * w_wheel_to_c;
                    dq_blend = clampf(dq_blend, -dq_cap_to_c, dq_cap_to_c);
                    _lowCmd->motorCmd[i].dq = dq_blend;
                } else {
                    float dq_blend = lomo_dq_at_trans[i] * (1.0f - w_wheel_from_c) +
                                     dq_target[i] * w_wheel_from_c;
                    dq_blend = clampf(dq_blend, -dq_cap_from_c, dq_cap_from_c);
                    _lowCmd->motorCmd[i].dq = dq_blend;
                }
            } else {
                const float q_ref =
                    lomo_q_at_trans[i] * (1.0f - s_pose) + goal_pose[i] * s_pose;
                const float q_pol = q_target[i];
                float w_leg_policy_mix = w_pol_leg;
                float dq_scale_leg = 1.0f;
                if (lomo_morph_to_c) {
                    dq_scale_leg = clampf(0.35f + 0.65f * w_pol_leg, 0.0f, 1.0f);
                } else {
                    // stand腿位置跟踪延后；小腿更晚，减轻 RR/RL calf 交替滞后 没招了
                    const bool is_calf = ((i % 4) == 2);
                    const float start_p = is_calf ? kLomoMorphFromCCalfPolicyStartProgress
                                                : kLomoMorphFromCLegPolicyStartProgress;
                    if (progress < start_p) {
                        w_leg_policy_mix = 0.0f;
                    } else {
                        const float span = std::max(1e-5f, 1.0f - start_p);
                        w_leg_policy_mix = smoothstep01((progress - start_p) / span);
                    }
                    dq_scale_leg =
                        clampf(0.2f + 0.8f * w_leg_policy_mix, 0.0f, 1.0f);
                }
                _lowCmd->motorCmd[i].q =
                    q_ref * (1.0f - w_leg_policy_mix) + q_pol * w_leg_policy_mix;
                _lowCmd->motorCmd[i].dq = dq_target[i] * dq_scale_leg;
            }
        }
        --lomo_morph_remaining;
    } else if (lomo_switch_blend_count > 0 && lomo_switch_blend_total > 0) {
        const float blend_ratio =
            1.0f - static_cast<float>(lomo_switch_blend_count) /
                       static_cast<float>(lomo_switch_blend_total);
        for (int i = 0; i < 16; ++i) {
            _lowCmd->motorCmd[i].q =
                lomo_prev_q_cmd[i] * (1.0f - blend_ratio) + q_target[i] * blend_ratio;
            _lowCmd->motorCmd[i].dq =
                lomo_prev_dq_cmd[i] * (1.0f - blend_ratio) + dq_target[i] * blend_ratio;
        }
        --lomo_switch_blend_count;
    } else {
        for (int i = 0; i < 16; ++i) {
            _lowCmd->motorCmd[i].q = q_target[i];
            _lowCmd->motorCmd[i].dq = dq_target[i];
        }
    }
}
#endif

Eigen::Vector3d State_Rl::quat_rotate_inverse(const Eigen::Vector4d& q, const Eigen::Vector3d& v) {
    double q_w = q[3]; // 提取四元数的实部 w
    Eigen::Vector3d q_vec(q[0], q[1], q[2]); // 提取四元数的虚部 xyz
    Eigen::Vector3d a = v * (2.0 * q_w * q_w - 1.0);

    // 计算b = cross(q_vec, v) * 2.0 * q_w
    Eigen::Vector3d b = q_vec.cross(v) * 2.0 * q_w;

    // 计算c = q_vec * (q_vec.transpose() * v) * 2.0
    Eigen::Vector3d c = q_vec * (q_vec.transpose() * v) * 2.0;
    return a - b + c;
}
Vec3 State_Rl::quaternion_to_euler_array(Vec4 quat){
    double x = quat[1];
    double y = quat[2];
    double z = quat[3];
    double w = quat[0];
    double t0, t1, t2, t3,t4;
    double roll_x, pitch_y, yaw_z;
    t0 = +2.0 * (w * x + y * z);
    t1 = +1.0 - 2.0 * (x * x + y * y);
    roll_x = std::atan2(t0, t1);
    
    t2 = +2.0 * (w * y - z * x);
    t2 = std::max(-1.0, std::min(t2, 1.0));
    pitch_y = - std::asin(t2);
    
    t3 = +2.0 * (w * z + x * y);
    t4 = +1.0 - 2.0 * (y * y + z * z);
    yaw_z =  std::atan2(t3, t4);
    return {roll_x, pitch_y, yaw_z};
}
void State_Rl::test_motor(){
    float output_angle_d;
    output_angle_d = output_angle_c + 10 * sin(2*PI*sin_counter);
    float rotor_angle_d = (output_angle_d * (PI/180));
    _lowCmd->motorCmd[2].q=rotor_angle_d;
}
void State_Rl::speed_limit(){
    auto ramp = [](float& cur, float target, float step){
        if(std::abs(target - cur) > step)
            cur += (target > cur) ? step : -step;
        else
            cur = target;
    };
#ifdef RL_MODE_LOMO
    if (lomo_auto_mode_) {
        ramp(_userValue.ly, -(_lowState->barrier.x),   0.05f);
        ramp(_userValue.lx, -(_lowState->barrier.y),   0.05f);
        ramp(_userValue.rx, -(_lowState->barrier.yaw), 0.05f);
        _userValue.ry = 0.0f;
    } else {
        ramp(_userValue.lx, _lowState->userValue.lx, 0.05f);
        ramp(_userValue.ly, _lowState->userValue.ly, 0.05f);
        ramp(_userValue.rx, _lowState->userValue.rx, 0.05f);
        ramp(_userValue.ry, _lowState->userValue.ry, 0.05f);
    }
#elif defined(AUTO_REAL_ROBOT)
        _userValue.ly = -(_lowState->cmd.x);
        _userValue.lx = -(_lowState->cmd.y);
        _userValue.rx = -(_lowState->cmd.yaw);
        _userValue.ry = 0.0f;
#else
    ramp(_userValue.lx, _lowState->userValue.lx, 0.05f);
    ramp(_userValue.ly, _lowState->userValue.ly, 0.05f);
    ramp(_userValue.rx, _lowState->userValue.rx, 0.05f);
    ramp(_userValue.ry, _lowState->userValue.ry, 0.05f);
#endif
}
void State_Rl::normalize_l2_inplace(float* arr, int size, float eps) {
    // 1. 计算 L2 范数
    float norm = 0.0f;
    for (int i = 0; i < size; i++) {
        norm += arr[i] * arr[i];
    }
    norm = std::sqrt(norm);

    // 2. 防止除以�?
    norm = std::max(norm, eps);

    // 3. 归一化（原地修改�?
    for (int i = 0; i < size; i++) {
        arr[i] /= norm;
    }
}
