/**********************************************************************
 Copyright (c) 2020-2023, Unitree Robotics.Co.Ltd. All rights reserved.
***********************************************************************/
#ifndef State_RL_H
#define State_RL_H

#include "FSM/FSMState.h"
#include "control/rl_Inference.h"
#include <atomic>
#ifdef COMPILE_WITH_REAL_ROBOT
#include <std_msgs/msg/int32.hpp>
#include <rclcpp/rclcpp.hpp>
#endif

#define Num_dof 16
#define PI 3.141592653589793f

#ifdef RL_MODE_LOMO
// ---------- LOMO ----------
#define LOMO_OBS_DIM 57
#define LOMO_HISTORY 6
#define LOMO_POLICY_INPUT (LOMO_OBS_DIM * LOMO_HISTORY)
#else
// ---------- JJP： qua / legged 等 ----------
#define obs_scales_lin_vel  2
#define obs_scales_ang_vel  0.25
#define obs_scales_dof_pos  1
#define obs_scales_dof_vel  0.05


// -----------------------------legged---------------------------------
#define N_proprio_legged  57
#define Num_observations_legged 57
// #define Num_encoder_legged 32
#define History_len_legged 1
// #define Num_dof 16

// -----------------------------qua---------------------------------
#define N_proprio_qua  57
#define Num_observations_qua  57*5
#define Num_encoder_qua  32
#define History_len_qua  5

// --------------------------auto----------------------------------
// bool   Barrier_auto=false;

// #define PI 3.141592653589793f
#endif

class State_Rl : public FSMState{
public:
    State_Rl(CtrlComponents *ctrlComp);
    ~State_Rl(){}
    void enter();
    void run();
    void exit();
    FSMStateName checkChange();

#ifdef RL_MODE_LOMO
    void stateMachine_lomo();
    void mnnInference_lomo();
#ifdef COMPILE_WITH_REAL_ROBOT
    void lomoModeCmdCallback(const std_msgs::msg::Int32::SharedPtr msg);
#endif
#elif defined(RL_MODE_JJP)
    void mnnInference_legged();
    void stateMachine_legged();
    void mnnInference_qua();
    void stateMachine_qua();
#endif

    void test_motor();
    void speed_limit();
    void normalize_l2_inplace(float* arr, int size, float eps = 1e-12f);

    float gear_ratio;
    int time_rl; 
    Eigen::Vector3d quat_rotate_inverse(const Eigen::Vector4d& q, const Eigen::Vector3d& v); 

#ifdef RL_MODE_JJP
    std::vector<float> default_dof_pos={
                    0.00, 0.80, -1.50,0.00,
                    0.00, 0.80, -1.50,0.00,
                    0.00, 1.0, -1.50,0.00,
                    0.00, 1.0, -1.50,0.00};//#默认角度需要与isacc一致
#endif//RL_MODE_JJP
    
    Vec3 quaternion_to_euler_array(Vec4 quat);
#ifdef RL_MODE_JJP
    std::shared_ptr<rl_Inference> rlptr = nullptr;
    std::shared_ptr<rl_Inference> adaptationNetPtr = nullptr;
    bool change_model_ptr=false;
    std::shared_ptr<rl_Inference> change_model = nullptr;
#endif
#ifdef RL_MODE_LOMO
    std::shared_ptr<rl_Inference> rlptr_lomo_a = nullptr;
    std::shared_ptr<rl_Inference> rlptr_lomo_b = nullptr;
    std::shared_ptr<rl_Inference> rlptr_lomo_c = nullptr;
#endif
    
    int modle;
    float sin_counter;
    float output_angle_c;
    float proj_gravity[3];


    // -----------------------legged------------------------
    #ifdef RL_MODE_JJP
    float obs_legged[N_proprio_legged];
    float encoder_input_legged[Num_observations_legged];
    float obs_history_legged[History_len_legged*N_proprio_legged];
    float policy_input_legged[Num_observations_legged];
    float action_cmd_legged[Num_dof];
    float last_action_cmd_legged[Num_dof];
    // -----------------------qua------------------------
    float obs_qua[N_proprio_qua];
    float encoder_input_qua[Num_observations_qua];
    float encoder_output_qua[Num_encoder_qua];
    float obs_history_qua[History_len_qua*N_proprio_qua];
    float policy_input_qua[N_proprio_qua+Num_encoder_qua];
    float action_cmd_qua[Num_dof];
    float last_action_cmd_qua[Num_dof];
    float last_x;
    float last_y;
    float last_z;
#endif

#ifdef RL_MODE_LOMO
    float lomo_obs_step[LOMO_OBS_DIM];
    float lomo_obs_history_a[LOMO_HISTORY][LOMO_OBS_DIM];
    float lomo_obs_history_b[LOMO_HISTORY][LOMO_OBS_DIM];
    float lomo_obs_history_c[LOMO_HISTORY][LOMO_OBS_DIM];
    float lomo_policy_input[LOMO_POLICY_INPUT];
    float action_cmd_lomo[Num_dof];
    float last_action_cmd_lomo_a[Num_dof];
    float last_action_cmd_lomo_b[Num_dof];
    float last_action_cmd_lomo_c[Num_dof];
    bool lomo_history_inited_a = false;
    bool lomo_history_inited_b = false;
    bool lomo_history_inited_c = false;
    int lomo_mode = 0;  // 0: A, 1: B, 2: C
    bool lomo_switch_key_latched = false;
    int lomo_switch_blend_count = 0;
    int lomo_switch_blend_total = 0;
    int lomo_morph_remaining = 0;
    int lomo_morph_total = 0;
    bool lomo_morph_to_c = false;
    float lomo_q_at_trans[Num_dof];
    float lomo_dq_at_trans[Num_dof];
    float lomo_prev_q_cmd[Num_dof];
    float lomo_prev_dq_cmd[Num_dof];
#ifdef COMPILE_WITH_REAL_ROBOT
    rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr lomo_mode_sub_;
    rclcpp::Node::SharedPtr lomo_node_;
#endif
    std::atomic<int> lomo_pending_mode_{-1};
    bool lomo_auto_mode_ = false;
#endif

};

#endif  // FREESTAND_H
