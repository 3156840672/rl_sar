#ifndef GO1_FSM_HPP
#define GO1_FSM_HPP

#include "fsm_go2.hpp"

namespace go1_fsm
{
class Passive : public go2_fsm::RLFSMStatePassive
{
public:
    explicit Passive(RL *rl) : go2_fsm::RLFSMStatePassive(rl) {}

    void Run() override
    {
        const auto &pose = rl.params.Get<std::vector<float>>("default_dof_pos");
        const auto &kp = rl.params.Get<std::vector<float>>("fixed_kp");
        const auto &kd = rl.params.Get<std::vector<float>>("fixed_kd");
        for (int i = 0; i < rl.params.Get<int>("num_of_dofs"); ++i)
        {
            fsm_command->motor_command.q[i] = pose[i];
            fsm_command->motor_command.dq[i] = 0;
            fsm_command->motor_command.kp[i] = kp[i];
            fsm_command->motor_command.kd[i] = kd[i];
            fsm_command->motor_command.tau[i] = 0;
        }
    }
};

class GetUp : public go2_fsm::RLFSMStateGetUp
{
public:
    explicit GetUp(RL *rl) : go2_fsm::RLFSMStateGetUp(rl)
    {
        pre_running_pos = rl->params.Get<std::vector<float>>("default_dof_pos");
    }
};

class Locomotion : public go2_fsm::RLFSMStateRLLocomotion
{
public:
    explicit Locomotion(RL *rl) : go2_fsm::RLFSMStateRLLocomotion(rl) {}

    void Enter() override
    {
        rl.episode_length_buf = 0;
        rl.config_name = "mob";
        try
        {
            rl.InitRL("go1/mob");
            rl.now_state = *fsm_state;
        }
        catch (const std::exception &e)
        {
            std::cout << LOGGER::ERROR << "Go1 InitRL failed: " << e.what() << std::endl;
            rl.rl_init_done = false;
            rl.fsm.RequestStateChange("RLFSMStatePassive");
        }
    }

    void Run() override
    {
        if (!rl.rl_init_done) rl.rl_init_done = true;
        auto &b = rl.obs.behavior;
        const auto key = rl.control.current_keyboard;
        const auto pad = rl.control.current_gamepad;
        if (key == Input::Keyboard::Num2) b[0] = b[1] = b[2] = 0.0f;
        if (key == Input::Keyboard::Num3) { b[0] = 0.5f; b[1] = b[2] = 0.0f; }
        if (key == Input::Keyboard::Num4) { b[1] = 0.5f; b[0] = b[2] = 0.0f; }
        if (key == Input::Keyboard::Num5) { b[2] = 0.5f; b[0] = b[1] = 0.0f; }
        if (pad == Input::Gamepad::Y)
        {
            if (b[0] == 0.5f) { b[0] = 0.0f; b[1] = 0.5f; }
            else if (b[1] == 0.5f) { b[1] = 0.0f; b[2] = 0.5f; }
            else if (b[2] == 0.5f) { b[2] = 0.0f; }
            else { b[0] = 0.5f; }
        }
        if (key == Input::Keyboard::Z || pad == Input::Gamepad::LB) b[4] = std::clamp(b[4] - 0.01f, 0.20f, 0.38f);
        if (key == Input::Keyboard::X || pad == Input::Gamepad::RB) b[4] = std::clamp(b[4] + 0.01f, 0.20f, 0.38f);
        if (key == Input::Keyboard::C || pad == Input::Gamepad::DPadLeft) b[5] = std::clamp(b[5] - 0.01f, -0.15f, 0.15f);
        if (key == Input::Keyboard::V || pad == Input::Gamepad::DPadRight) b[5] = std::clamp(b[5] + 0.01f, -0.15f, 0.15f);
        if (key == Input::Keyboard::F || pad == Input::Gamepad::DPadDown) b[3] = std::clamp(b[3] - 0.1f, 1.5f, 4.0f);
        if (key == Input::Keyboard::G || pad == Input::Gamepad::DPadUp) b[3] = std::clamp(b[3] + 0.1f, 1.5f, 4.0f);
        if (key == Input::Keyboard::B || pad == Input::Gamepad::LB_DPadDown) b[6] = std::clamp(b[6] - 0.01f, 0.22f, 0.40f);
        if (key == Input::Keyboard::M || pad == Input::Gamepad::LB_DPadUp) b[6] = std::clamp(b[6] + 0.01f, 0.22f, 0.40f);
        if (key == Input::Keyboard::H || pad == Input::Gamepad::LB_DPadLeft) b[7] = std::clamp(b[7] - 0.01f, 0.04f, 0.18f);
        if (key == Input::Keyboard::J || pad == Input::Gamepad::LB_DPadRight) b[7] = std::clamp(b[7] + 0.01f, 0.04f, 0.18f);
        RLControl();
    }
};
}

class Go1FSMFactory : public FSMFactory
{
public:
    explicit Go1FSMFactory(const std::string &initial) : initial_(initial) {}
    std::shared_ptr<FSMState> CreateState(void *context, const std::string &name) override
    {
        auto *rl = static_cast<RL *>(context);
        if (name == "RLFSMStatePassive") return std::make_shared<go1_fsm::Passive>(rl);
        if (name == "RLFSMStateGetUp") return std::make_shared<go1_fsm::GetUp>(rl);
        if (name == "RLFSMStateGetDown") return std::make_shared<go2_fsm::RLFSMStateGetDown>(rl);
        if (name == "RLFSMStateRLLocomotion") return std::make_shared<go1_fsm::Locomotion>(rl);
        return nullptr;
    }
    std::string GetType() const override { return "go1"; }
    std::vector<std::string> GetSupportedStates() const override
    {
        return {"RLFSMStatePassive", "RLFSMStateGetUp", "RLFSMStateGetDown", "RLFSMStateRLLocomotion"};
    }
    std::string GetInitialState() const override { return initial_; }
private:
    std::string initial_;
};

REGISTER_FSM_FACTORY(Go1FSMFactory, "RLFSMStatePassive")

#endif // GO1_FSM_HPP
