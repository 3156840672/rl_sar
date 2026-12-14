/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

#include "rl_sim_mujoco.hpp"
#include <filesystem>
#include <fstream>

class Go1GlfwAdapter : public mj::GlfwAdapter
{
public:
    explicit Go1GlfwAdapter(std::function<void(Input::Keyboard)> on_key) : on_key_(std::move(on_key)) {}

    void OnKey(int key, int scancode, int act) override
    {
        Input::Keyboard command = Input::Keyboard::None;
        if (key >= GLFW_KEY_A && key <= GLFW_KEY_Z &&
            std::string("ABCDEFGHJMNPQRSVWXZ").find(static_cast<char>(key)) != std::string::npos)
        {
            command = static_cast<Input::Keyboard>(static_cast<int>(Input::Keyboard::A) + key - GLFW_KEY_A);
        }
        else if ((key >= GLFW_KEY_0 && key <= GLFW_KEY_5) || key == GLFW_KEY_9)
        {
            command = static_cast<Input::Keyboard>(static_cast<int>(Input::Keyboard::Num0) + key - GLFW_KEY_0);
        }
        else if (key == GLFW_KEY_SPACE) command = Input::Keyboard::Space;
        else if (key == GLFW_KEY_ENTER || key == GLFW_KEY_KP_ENTER) command = Input::Keyboard::Enter;

        if (command != Input::Keyboard::None)
        {
            if (act == GLFW_PRESS) on_key_(command);
            return;
        }
        mj::GlfwAdapter::OnKey(key, scancode, act);
    }

private:
    std::function<void(Input::Keyboard)> on_key_;
};

RL_Sim* RL_Sim::instance = nullptr;

RL_Sim::RL_Sim(int argc, char **argv)
{
    // Set static instance pointer early for signal handler
    instance = this;

    if (argc < 3)
    {
        std::cout << LOGGER::ERROR << "Usage: " << argv[0] << " robot_name scene_name" << std::endl;
        throw std::runtime_error("Invalid arguments");
    }
    else
    {
        this->robot_name = argv[1];
        this->scene_name = argv[2];
    }

    this->ang_vel_axis = "body";

    // now launch mujoco
    std::cout << LOGGER::INFO << "[MuJoCo] Launching..." << std::endl;

    // display an error if running on macOS under Rosetta 2
#if defined(__APPLE__) && defined(__AVX__)
    if (rosetta_error_msg)
    {
        DisplayErrorDialogBox("Rosetta 2 is not supported", rosetta_error_msg);
        std::exit(1);
    }
#endif

    // print version, check compatibility
    std::cout << LOGGER::INFO << "[MuJoCo] Version: " << mj_versionString() << std::endl;
    if (mjVERSION_HEADER != mj_version())
    {
        mju_error("Headers and library have different versions");
    }

    // scan for libraries in the plugin directory to load additional plugins
    scanPluginLibraries();

    mjvCamera cam;
    mjv_defaultCamera(&cam);

    mjvOption opt;
    mjv_defaultOption(&opt);

    mjvPerturb pert;
    mjv_defaultPerturb(&pert);

    // simulate object encapsulates the UI
    std::unique_ptr<mj::GlfwAdapter> ui_adapter;
    if (this->robot_name == "go1")
    {
        ui_adapter = std::make_unique<Go1GlfwAdapter>([this](Input::Keyboard key) { viewer_keys.push(key); });
    }
    else
    {
        ui_adapter = std::make_unique<mj::GlfwAdapter>();
    }
    sim = std::make_unique<mj::Simulate>(
        std::move(ui_adapter), &cam, &opt, &pert, /* is_passive = */ false);

    std::string filename = std::string(CMAKE_CURRENT_SOURCE_DIR) + "/../rl_sar_zoo/" + this->robot_name + "_description/mjcf/" + this->scene_name + ".xml";

    // start physics thread
    std::thread physicsthreadhandle(&PhysicsThread, sim.get(), filename.c_str());
    physicsthreadhandle.detach();

    while (1)
    {
        if (d)
        {
            std::cout << LOGGER::INFO << "[MuJoCo] Data prepared" << std::endl;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }

    this->mj_model = m;
    this->mj_data = d;
    this->SetupSysJoystick("/dev/input/js0", 16); // 16 bits joystick
    if (this->robot_name == "go1")
    {
        const auto name_path = std::filesystem::path("/sys/class/input") /
            std::filesystem::path("/dev/input/js0").filename() / ".." / "name";
        std::ifstream name_file(name_path);
        std::string joystick_name;
        std::getline(name_file, joystick_name);
        if (joystick_name == "Microsoft Thunderobot G30S TE")
        {
            this->js_btn_X = 3;
            this->js_btn_Y = 4;
            this->js_btn_LB = 6;
            this->js_btn_RB = 7;
            this->js_btn_LStick = 13;
            this->js_btn_RStick = 14;
        }
        if (const char *button = std::getenv("RL_SAR_JS_RB"))
        {
            this->js_btn_RB = std::stoi(button);
            if (this->js_btn_RB < 0 || this->js_btn_RB >= 20)
                throw std::runtime_error("RL_SAR_JS_RB must be a button index from 0 to 19");
        }
        if (!joystick_name.empty())
            std::cout << LOGGER::INFO << "[Joystick] " << joystick_name
                      << " A=" << this->js_btn_A << " B=" << this->js_btn_B
                      << " X=" << this->js_btn_X << " Y=" << this->js_btn_Y
                      << " LB=" << this->js_btn_LB << " RB=" << this->js_btn_RB << std::endl;
    }

    // read params from yaml
    this->ReadYaml(this->robot_name, "base.yaml");

    if (this->robot_name == "go1" || this->robot_name == "as2w")
    {
        const std::lock_guard<std::recursive_mutex> lock(sim->mtx);
        int home = mj_name2id(this->mj_model, mjOBJ_KEY, "home");
        if (home < 0) throw std::runtime_error("Missing home keyframe");
        mj_resetDataKeyframe(this->mj_model, this->mj_data, home);
        mj_forward(this->mj_model, this->mj_data);
    }

    // auto load FSM by robot_name
    if (FSMManager::GetInstance().IsTypeSupported(this->robot_name))
    {
        auto fsm_ptr = FSMManager::GetInstance().CreateFSM(this->robot_name, this);
        if (fsm_ptr)
        {
            this->fsm = *fsm_ptr;
        }
    }
    else
    {
        std::cout << LOGGER::ERROR << "[FSM] No FSM registered for robot: " << this->robot_name << std::endl;
    }

    // init robot
    this->InitJointNum(this->params.Get<int>("num_of_dofs"));
    this->InitOutputs();
    this->InitControl();

    // loop
    this->loop_control = std::make_shared<LoopFunc>("loop_control", this->params.Get<float>("dt"), std::bind(&RL_Sim::RobotControl, this));
    this->loop_rl = std::make_shared<LoopFunc>("loop_rl", this->params.Get<float>("dt") * this->params.Get<int>("decimation"), std::bind(&RL_Sim::RunModel, this));
    this->loop_control->start();
    this->loop_rl->start();

    // keyboard
    this->loop_keyboard = std::make_shared<LoopFunc>("loop_keyboard", 0.05, std::bind(&RL_Sim::KeyboardInterface, this));
    this->loop_keyboard->start();

    // joystick
    this->loop_joystick = std::make_shared<LoopFunc>("loop_joystick", 0.01, std::bind(&RL_Sim::GetSysJoystick, this));
    this->loop_joystick->start();

#ifdef PLOT
    this->plot_t = std::vector<int>(this->plot_size, 0);
    this->plot_real_joint_pos.resize(this->params.Get<int>("num_of_dofs"));
    this->plot_target_joint_pos.resize(this->params.Get<int>("num_of_dofs"));
    for (auto &vector : this->plot_real_joint_pos) { vector = std::vector<float>(this->plot_size, 0); }
    for (auto &vector : this->plot_target_joint_pos) { vector = std::vector<float>(this->plot_size, 0); }
    this->loop_plot = std::make_shared<LoopFunc>("loop_plot", 0.001, std::bind(&RL_Sim::Plot, this));
    this->loop_plot->start();
#endif
#ifdef CSV_LOGGER
    this->CSVInit(this->robot_name);
#endif

    std::cout << LOGGER::INFO << "RL_Sim start" << std::endl;

    // start simulation UI loop (blocking call)
    sim->RenderLoop();
}

RL_Sim::~RL_Sim()
{
    // Clear static instance pointer
    instance = nullptr;

    this->loop_keyboard->shutdown();
    this->loop_joystick->shutdown();
    this->loop_control->shutdown();
    this->loop_rl->shutdown();
#ifdef PLOT
    this->loop_plot->shutdown();
#endif
    std::cout << LOGGER::INFO << "RL_Sim exit" << std::endl;
}

void RL_Sim::GetState(RobotState<float> *state)
{
    if (mj_data)
    {
        state->imu.quaternion[0] = mj_data->sensordata[3 * this->params.Get<int>("num_of_dofs") + 0];
        state->imu.quaternion[1] = mj_data->sensordata[3 * this->params.Get<int>("num_of_dofs") + 1];
        state->imu.quaternion[2] = mj_data->sensordata[3 * this->params.Get<int>("num_of_dofs") + 2];
        state->imu.quaternion[3] = mj_data->sensordata[3 * this->params.Get<int>("num_of_dofs") + 3];

        state->imu.gyroscope[0] = mj_data->sensordata[3 * this->params.Get<int>("num_of_dofs") + 4];
        state->imu.gyroscope[1] = mj_data->sensordata[3 * this->params.Get<int>("num_of_dofs") + 5];
        state->imu.gyroscope[2] = mj_data->sensordata[3 * this->params.Get<int>("num_of_dofs") + 6];

        for (int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i)
        {
            state->motor_state.q[i] = mj_data->sensordata[this->params.Get<std::vector<int>>("joint_mapping")[i]];
            state->motor_state.dq[i] = mj_data->sensordata[this->params.Get<std::vector<int>>("joint_mapping")[i] + this->params.Get<int>("num_of_dofs")];
            state->motor_state.tau_est[i] = mj_data->sensordata[this->params.Get<std::vector<int>>("joint_mapping")[i] + 2 * this->params.Get<int>("num_of_dofs")];
        }
    }
}

void RL_Sim::SetCommand(const RobotCommand<float> *command)
{
    if (mj_data)
    {
        for (int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i)
        {
            mj_data->ctrl[this->params.Get<std::vector<int>>("joint_mapping")[i]] =
                command->motor_command.tau[i] +
                command->motor_command.kp[i] * (command->motor_command.q[i] - mj_data->sensordata[this->params.Get<std::vector<int>>("joint_mapping")[i]]) +
                command->motor_command.kd[i] * (command->motor_command.dq[i] - mj_data->sensordata[this->params.Get<std::vector<int>>("joint_mapping")[i] + this->params.Get<int>("num_of_dofs")]);
        }
    }
}

void RL_Sim::RobotControl()
{
    // Lock the sim mutex once for the entire control cycle to prevent race conditions
    const std::lock_guard<std::recursive_mutex> lock(sim->mtx);

    Input::Keyboard viewer_key;
    if (this->viewer_keys.try_pop(viewer_key)) this->control.SetKeyboard(viewer_key);

    this->GetState(&this->robot_state);

    this->StateController(&this->robot_state, &this->robot_command);

    if (this->control.current_keyboard == Input::Keyboard::R || this->control.current_gamepad == Input::Gamepad::RB_Y)
    {
        if (this->mj_model && this->mj_data)
        {
            if (this->robot_name == "go1" || this->robot_name == "as2w")
            {
                mj_resetDataKeyframe(this->mj_model, this->mj_data,
                    mj_name2id(this->mj_model, mjOBJ_KEY, "home"));
            }
            else
            {
                mj_resetData(this->mj_model, this->mj_data);
            }
            mj_forward(this->mj_model, this->mj_data);
        }
    }
    if (this->control.current_keyboard == Input::Keyboard::Enter || this->control.current_gamepad == Input::Gamepad::RB_X)
    {
        if (simulation_running)
        {
            sim->run = 0;
            std::cout << std::endl << LOGGER::INFO << "Simulation Stop" << std::endl;
        }
        else
        {
            sim->run = 1;
            std::cout << std::endl << LOGGER::INFO << "Simulation Start" << std::endl;
        }
        simulation_running = !simulation_running;
    }

    this->control.ClearInput();

    this->SetCommand(&this->robot_command);
}

void RL_Sim::SetupSysJoystick(const std::string& device, int bits)
{
    this->sys_js = std::make_unique<Joystick>(device);
    if (!this->sys_js->isFound())
    {
        std::cout << LOGGER::ERROR << "Joystick [" << device << "] open failed." << std::endl;
        // exit(1);
    }

    this->sys_js_max_value = (1 << (bits - 1));
}

void RL_Sim::GetSysJoystick()
{
    // Clear all button event states
    for (int i = 0; i < 20; ++i)
    {
        this->sys_js_button[i].on_press = false;
        this->sys_js_button[i].on_release = false;
    }

    // Check if joystick is valid before using
    if (!this->sys_js)
    {
        return;
    }

    while (this->sys_js->sample(&this->sys_js_event))
    {
        if (this->sys_js_event.isButton() && this->sys_js_event.number < 20)
        {
            this->sys_js_button[this->sys_js_event.number].update(this->sys_js_event.value);
        }
        else if (this->sys_js_event.isAxis() && this->sys_js_event.number < 10)
        {
            this->sys_js_axis_seen[this->sys_js_event.number] = true;
            double normalized = double(this->sys_js_event.value) / this->sys_js_max_value;
            if (std::abs(normalized) < this->axis_deadzone)
            {
                this->sys_js_axis[this->sys_js_event.number] = 0;
            }
            else
            {
                this->sys_js_axis[this->sys_js_event.number] = this->sys_js_event.value;
            }
        }
    }

    const int dpad_x = (this->sys_js_axis[6] > 0) - (this->sys_js_axis[6] < 0);
    const int dpad_y = (this->sys_js_axis[7] > 0) - (this->sys_js_axis[7] < 0);
    const bool dpad_x_event = this->robot_name != "go1" || (dpad_x != 0 && dpad_x != this->dpad_x_last);
    const bool dpad_y_event = this->robot_name != "go1" || (dpad_y != 0 && dpad_y != this->dpad_y_last);
    const bool lb_press = this->sys_js_button[this->js_btn_LB].on_press;
    const bool rb_press = this->sys_js_button[this->js_btn_RB].on_press;

    if (this->sys_js_button[this->js_btn_A].on_press) this->control.SetGamepad(Input::Gamepad::A);
    if (this->sys_js_button[this->js_btn_B].on_press) this->control.SetGamepad(Input::Gamepad::B);
    if (this->sys_js_button[this->js_btn_X].on_press) this->control.SetGamepad(Input::Gamepad::X);
    if (this->sys_js_button[this->js_btn_Y].on_press) this->control.SetGamepad(Input::Gamepad::Y);
    if (this->sys_js_button[this->js_btn_LB].on_press) this->control.SetGamepad(Input::Gamepad::LB);
    if (this->sys_js_button[this->js_btn_RB].on_press) this->control.SetGamepad(Input::Gamepad::RB);
    if (this->sys_js_button[this->js_btn_LStick].on_press) this->control.SetGamepad(Input::Gamepad::LStick);
    if (this->sys_js_button[this->js_btn_RStick].on_press) this->control.SetGamepad(Input::Gamepad::RStick);
    if (dpad_y < 0 && dpad_y_event) this->control.SetGamepad(Input::Gamepad::DPadUp);
    if (dpad_y > 0 && dpad_y_event) this->control.SetGamepad(Input::Gamepad::DPadDown);
    if (dpad_x > 0 && dpad_x_event) this->control.SetGamepad(Input::Gamepad::DPadLeft);
    if (dpad_x < 0 && dpad_x_event) this->control.SetGamepad(Input::Gamepad::DPadRight);
    if (this->sys_js_button[this->js_btn_LB].pressed && this->sys_js_button[this->js_btn_A].on_press) this->control.SetGamepad(Input::Gamepad::LB_A);
    if (this->sys_js_button[this->js_btn_LB].pressed && this->sys_js_button[this->js_btn_B].on_press) this->control.SetGamepad(Input::Gamepad::LB_B);
    if (this->sys_js_button[this->js_btn_LB].pressed && this->sys_js_button[this->js_btn_X].on_press) this->control.SetGamepad(Input::Gamepad::LB_X);
    if (this->sys_js_button[this->js_btn_LB].pressed && this->sys_js_button[this->js_btn_Y].on_press) this->control.SetGamepad(Input::Gamepad::LB_Y);
    if (this->sys_js_button[this->js_btn_LB].pressed && this->sys_js_button[this->js_btn_LStick].on_press) this->control.SetGamepad(Input::Gamepad::LB_LStick);
    if (this->sys_js_button[this->js_btn_LB].pressed && this->sys_js_button[this->js_btn_RStick].on_press) this->control.SetGamepad(Input::Gamepad::LB_RStick);
    if (this->sys_js_button[this->js_btn_LB].pressed && (dpad_y_event || lb_press) && dpad_y < 0) this->control.SetGamepad(Input::Gamepad::LB_DPadUp);
    if (this->sys_js_button[this->js_btn_LB].pressed && (dpad_y_event || lb_press) && dpad_y > 0) this->control.SetGamepad(Input::Gamepad::LB_DPadDown);
    if (this->sys_js_button[this->js_btn_LB].pressed && (dpad_x_event || lb_press) && dpad_x > 0) this->control.SetGamepad(Input::Gamepad::LB_DPadLeft);
    if (this->sys_js_button[this->js_btn_LB].pressed && (dpad_x_event || lb_press) && dpad_x < 0) this->control.SetGamepad(Input::Gamepad::LB_DPadRight);
    if (this->sys_js_button[this->js_btn_RB].pressed && this->sys_js_button[this->js_btn_A].on_press) this->control.SetGamepad(Input::Gamepad::RB_A);
    if (this->sys_js_button[this->js_btn_RB].pressed && this->sys_js_button[this->js_btn_B].on_press) this->control.SetGamepad(Input::Gamepad::RB_B);
    if (this->sys_js_button[this->js_btn_RB].pressed && this->sys_js_button[this->js_btn_X].on_press) this->control.SetGamepad(Input::Gamepad::RB_X);
    if (this->sys_js_button[this->js_btn_RB].pressed && this->sys_js_button[this->js_btn_Y].on_press) this->control.SetGamepad(Input::Gamepad::RB_Y);
    if (this->sys_js_button[this->js_btn_RB].pressed && this->sys_js_button[this->js_btn_LStick].on_press) this->control.SetGamepad(Input::Gamepad::RB_LStick);
    if (this->sys_js_button[this->js_btn_RB].pressed && this->sys_js_button[this->js_btn_RStick].on_press) this->control.SetGamepad(Input::Gamepad::RB_RStick);
    if (this->sys_js_button[this->js_btn_RB].pressed && (dpad_y_event || rb_press) && dpad_y < 0) this->control.SetGamepad(Input::Gamepad::RB_DPadUp);
    if (this->sys_js_button[this->js_btn_RB].pressed && (dpad_y_event || rb_press) && dpad_y > 0) this->control.SetGamepad(Input::Gamepad::RB_DPadDown);
    if (this->sys_js_button[this->js_btn_RB].pressed && (dpad_x_event || rb_press) && dpad_x > 0) this->control.SetGamepad(Input::Gamepad::RB_DPadLeft);
    if (this->sys_js_button[this->js_btn_RB].pressed && (dpad_x_event || rb_press) && dpad_x < 0) this->control.SetGamepad(Input::Gamepad::RB_DPadRight);
    if (this->sys_js_button[this->js_btn_LB].pressed && this->sys_js_button[this->js_btn_RB].on_press) this->control.SetGamepad(Input::Gamepad::LB_RB);

    this->dpad_x_last = dpad_x;
    this->dpad_y_last = dpad_y;

    if (this->robot_name == "go1" && !this->sys_js_axes_ready)
    {
        if (this->sys_js_axis_seen[0] && this->sys_js_axis_seen[1] && this->sys_js_axis_seen[3])
        {
            const int neutral = static_cast<int>(0.2f * this->sys_js_max_value);
            this->sys_js_axes_ready = std::abs(this->sys_js_axis[0]) < neutral &&
                std::abs(this->sys_js_axis[1]) < neutral &&
                std::abs(this->sys_js_axis[3]) < neutral;
            if (this->sys_js_axes_ready)
            {
                std::cout << LOGGER::INFO << "[Joystick] Stick axes centered; velocity input enabled" << std::endl;
            }
            else if (!this->sys_js_axes_warned)
            {
                std::cout << LOGGER::WARNING << "[Joystick] Sticks are not centered; velocity input disabled until they return to neutral" << std::endl;
                this->sys_js_axes_warned = true;
            }
        }
        if (!this->sys_js_axes_ready) return;
    }

    float ly = -float(this->sys_js_axis[1]) / float(this->sys_js_max_value);
    float lx = -float(this->sys_js_axis[0]) / float(this->sys_js_max_value);
    float rx = -float(this->sys_js_axis[3]) / float(this->sys_js_max_value);

    bool has_input = (ly != 0.0f || lx != 0.0f || rx != 0.0f);

    if (has_input)
    {
        this->control.x = ly;
        this->control.y = lx;
        this->control.yaw = rx;
        this->sys_js_active = true;
    }
    else if (this->sys_js_active)
    {
        this->control.x = 0.0f;
        this->control.y = 0.0f;
        this->control.yaw = 0.0f;
        this->sys_js_active = false;
    }
}

void RL_Sim::RunModel()
{
    if (this->rl_init_done && simulation_running)
    {
        this->episode_length_buf += 1;
        this->obs.ang_vel = this->robot_state.imu.gyroscope;
        this->obs.commands = {this->control.x, this->control.y, this->control.yaw};
        //not currently available for non-ros mujoco version
        // if (this->control.navigation_mode)
        // {
        //     this->obs.commands = {(float)this->cmd_vel.linear.x, (float)this->cmd_vel.linear.y, (float)this->cmd_vel.angular.z};
        // }
        this->obs.base_quat = this->robot_state.imu.quaternion;
        this->obs.dof_pos = this->robot_state.motor_state.q;
        this->obs.dof_vel = this->robot_state.motor_state.dq;

        // Read linear velocity from framelinvel sensor
        // Sensor order after joint data (3*num_dofs): framequat(4) + gyro(3) + accel(3) + framepos(3) + framelinvel(3)
        int lin_vel_offset = 3 * this->params.Get<int>("num_of_dofs") + 13;
        this->obs.lin_vel = {
            static_cast<float>(mj_data->sensordata[lin_vel_offset + 0]),
            static_cast<float>(mj_data->sensordata[lin_vel_offset + 1]),
            static_cast<float>(mj_data->sensordata[lin_vel_offset + 2])
        };

        this->obs.actions = this->Forward();
        if (this->robot_name == "go1" && this->config_name == "mob")
        {
            this->phase_cycle = std::fmod(this->phase_cycle +
                this->params.Get<float>("dt") * this->params.Get<int>("decimation") * this->obs.behavior[3], 1.0f);
        }
        this->ComputeOutput(this->obs.actions, this->output_dof_pos, this->output_dof_vel, this->output_dof_tau);

        if (!this->output_dof_pos.empty())
        {
            output_dof_pos_queue.push(this->output_dof_pos);
        }
        if (!this->output_dof_vel.empty())
        {
            output_dof_vel_queue.push(this->output_dof_vel);
        }
        if (!this->output_dof_tau.empty())
        {
            output_dof_tau_queue.push(this->output_dof_tau);
        }

        // this->TorqueProtect(this->output_dof_tau);
        // this->AttitudeProtect(this->robot_state.imu.quaternion, 75.0f, 75.0f);

#ifdef CSV_LOGGER
        std::vector<float> tau_est(this->params.Get<int>("num_of_dofs"), 0.0f);
        for (int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i)
        {
            tau_est[i] = this->joint_efforts[this->params.Get<std::vector<std::string>>("joint_controller_names")[i]];
        }
        this->CSVLogger(this->output_dof_tau, tau_est, this->obs.dof_pos, this->output_dof_pos, this->obs.dof_vel);
#endif
    }
}

std::vector<float> RL_Sim::Forward()
{
    std::unique_lock<std::mutex> lock(this->model_mutex, std::try_to_lock);

    // If model is being reinitialized, return previous actions to avoid blocking
    if (!lock.owns_lock())
    {
        std::cout << LOGGER::WARNING << "Model is being reinitialized, using previous actions" << std::endl;
        return this->obs.actions;
    }

    std::vector<float> clamped_obs = this->ComputeObservation();

    std::vector<float> actions;
    if (this->params.Get<std::vector<int>>("observations_history").size() != 0)
    {
        if (this->robot_name == "go1" && this->config_name == "mob" && this->episode_length_buf == 1)
        {
            this->history_obs_buf.reset({0}, clamped_obs);
        }
        this->history_obs_buf.insert(clamped_obs);
        this->history_obs = this->history_obs_buf.get_obs_vec(this->params.Get<std::vector<int>>("observations_history"));
        actions = this->model->forward({this->history_obs});
    }
    else
    {
        actions = this->model->forward({clamped_obs});
    }

    if (!this->params.Get<std::vector<float>>("clip_actions_upper").empty() && !this->params.Get<std::vector<float>>("clip_actions_lower").empty())
    {
        return clamp(actions, this->params.Get<std::vector<float>>("clip_actions_lower"), this->params.Get<std::vector<float>>("clip_actions_upper"));
    }
    else
    {
        return actions;
    }
}

void RL_Sim::Plot()
{
    this->plot_t.erase(this->plot_t.begin());
    this->plot_t.push_back(this->motiontime);
    plt::cla();
    plt::clf();
    for (int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i)
    {
        this->plot_real_joint_pos[i].erase(this->plot_real_joint_pos[i].begin());
        this->plot_target_joint_pos[i].erase(this->plot_target_joint_pos[i].begin());
        this->plot_real_joint_pos[i].push_back(mj_data->sensordata[i]);
        // this->plot_target_joint_pos[i].push_back();  // TODO
        plt::subplot(this->params.Get<int>("num_of_dofs"), 1, i + 1);
        plt::named_plot("_real_joint_pos", this->plot_t, this->plot_real_joint_pos[i], "r");
        plt::named_plot("_target_joint_pos", this->plot_t, this->plot_target_joint_pos[i], "b");
        plt::xlim(this->plot_t.front(), this->plot_t.back());
    }
    // plt::legend();
    plt::pause(0.01);
}

// Signal handler for Ctrl+C
void signalHandler(int signum)
{
    std::cout << LOGGER::INFO << "Received signal " << signum << ", exiting..." << std::endl;
    if (RL_Sim::instance && RL_Sim::instance->sim)
    {
        RL_Sim::instance->sim->exitrequest.store(1);
    }
}

int main(int argc, char **argv)
{
    signal(SIGINT, signalHandler);
    RL_Sim rl_sar(argc, argv);
    return 0;
}
