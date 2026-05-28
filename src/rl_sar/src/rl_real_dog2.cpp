/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

#include "rl_real_dog2.hpp"

// ============================================================================
// Constructor
// ============================================================================
RL_Real::RL_Real(int argc, char **argv)
{
    // ---- parse command-line arguments ----
    if (argc < 2)
    {
        std::cout << LOGGER::ERROR << "Usage: " << argv[0] << " <can_iface> [imu_device]" << std::endl;
        std::cout << LOGGER::INFO  << "  can_iface   CAN interface name, e.g. can0" << std::endl;
        std::cout << LOGGER::INFO  << "  imu_device  IMU serial device, default /dev/ttyUSB0" << std::endl;
        throw std::runtime_error("Invalid arguments");
    }
    this->can_ifname_  = argv[1];
    this->imu_device_  = (argc >= 3) ? argv[2] : "/dev/ttyUSB0";
    this->imu_baud_    = (argc >= 4) ? std::stoi(argv[3]) : 115200;
    this->ang_vel_axis = "body";

    // ---- robot identity ----
    this->robot_name = "dog2";
    this->ReadYaml(this->robot_name, "base.yaml");

    // ---- auto-load FSM by robot_name ----
    if (FSMManager::GetInstance().IsTypeSupported(this->robot_name))
    {
        auto fsm_ptr = FSMManager::GetInstance().CreateFSM(this->robot_name, this);
        if (fsm_ptr) this->fsm = *fsm_ptr;
    }
    else
    {
        std::cout << LOGGER::ERROR << "[FSM] No FSM registered for robot: " << this->robot_name << std::endl;
    }

#if defined(USE_ROS1) && defined(USE_ROS)
    ros::NodeHandle nh;
    this->cmd_vel_subscriber_ = nh.subscribe<geometry_msgs::Twist>(
        "/cmd_vel", 10, &RL_Real::CmdvelCallback, this);
#elif defined(USE_ROS2) && defined(USE_ROS)
    this->ros2_node_ = std::make_shared<rclcpp::Node>("rl_real_dog2");
    this->cmd_vel_subscriber_ = this->ros2_node_->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", rclcpp::SystemDefaultsQoS(),
        [this](const geometry_msgs::msg::Twist::SharedPtr msg) { this->CmdvelCallback(msg); });
#endif

    // ---- init CAN ----
    if (!this->CanInit(this->can_ifname_))
    {
        throw std::runtime_error("Failed to initialize CAN interface: " + this->can_ifname_);
    }

    // ---- init IMU serial ----
    if (!this->IMUInit(this->imu_device_, this->imu_baud_))
    {
        std::cout << LOGGER::WARNING << "IMU serial init failed on " << this->imu_device_
                  << ". Using zero IMU data." << std::endl;
    }

    // ---- init joystick ----
    this->SetupJoystick("/dev/input/js0", 16);

    // ---- init RL ----
    this->InitJointNum(this->params.Get<int>("num_of_dofs"));
    this->InitOutputs();
    this->InitControl();

    // ---- start loops ----
    this->loop_keyboard = std::make_shared<LoopFunc>(
        "loop_keyboard", 0.05, std::bind(&RL_Real::KeyboardInterface, this));
    this->loop_control  = std::make_shared<LoopFunc>(
        "loop_control",  this->params.Get<float>("dt"),
        std::bind(&RL_Real::RobotControl, this));
    this->loop_rl       = std::make_shared<LoopFunc>(
        "loop_rl",       this->params.Get<float>("dt") * this->params.Get<int>("decimation"),
        std::bind(&RL_Real::RunModel, this));
    this->loop_imu      = std::make_shared<LoopFunc>(
        "loop_imu",      0.005,   // 200 Hz IMU poll
        std::bind(&RL_Real::ReadIMUSerial, this));

    this->loop_keyboard->start();
    this->loop_control->start();
    this->loop_rl->start();
    this->loop_imu->start();

#ifdef PLOT
    this->plot_t_ = std::vector<int>(this->plot_size_, 0);
    this->plot_real_joint_pos_.resize(this->params.Get<int>("num_of_dofs"));
    this->plot_target_joint_pos_.resize(this->params.Get<int>("num_of_dofs"));
    for (auto &v : this->plot_real_joint_pos_)  v = std::vector<float>(this->plot_size_, 0);
    for (auto &v : this->plot_target_joint_pos_) v = std::vector<float>(this->plot_size_, 0);
    this->loop_plot = std::make_shared<LoopFunc>(
        "loop_plot", 0.002, std::bind(&RL_Real::Plot, this));
    this->loop_plot->start();
#endif

#ifdef CSV_LOGGER
    this->CSVInit(this->robot_name);
#endif

    std::cout << LOGGER::INFO << "RL_Real dog2 initialized. CAN: " << this->can_ifname_
              << ", IMU: " << this->imu_device_ << std::endl;
}

// ============================================================================
// Destructor
// ============================================================================
RL_Real::~RL_Real()
{
    this->loop_keyboard->shutdown();
    this->loop_control->shutdown();
    this->loop_rl->shutdown();
    this->loop_imu->shutdown();
#ifdef PLOT
    this->loop_plot->shutdown();
#endif
    if (this->can_socket_ >= 0) close(this->can_socket_);
    if (this->imu_fd_ >= 0)     close(this->imu_fd_);
    std::cout << LOGGER::INFO << "RL_Real dog2 exit" << std::endl;
}

// ============================================================================
// CAN Communication
// ============================================================================

bool RL_Real::CanInit(const std::string &ifname)
{
    // Create raw CAN socket
    int sock = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (sock < 0)
    {
        std::cout << LOGGER::ERROR << "socket(PF_CAN) failed: " << std::strerror(errno) << std::endl;
        return false;
    }

    // Get interface index
    struct ifreq ifr;
    std::strncpy(ifr.ifr_name, ifname.c_str(), IFNAMSIZ - 1);
    if (ioctl(sock, SIOCGIFINDEX, &ifr) < 0)
    {
        std::cout << LOGGER::ERROR << "ioctl(SIOCGIFINDEX) failed for " << ifname
                  << ": " << std::strerror(errno) << std::endl;
        close(sock);
        return false;
    }

    // Bind
    struct sockaddr_can addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.can_family  = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(sock, (struct sockaddr *)&addr, sizeof(addr)) < 0)
    {
        std::cout << LOGGER::ERROR << "bind() failed: " << std::strerror(errno) << std::endl;
        close(sock);
        return false;
    }

    // Set non-blocking so RecvMotorState doesn't stall
    int flags = fcntl(sock, F_GETFL, 0);
    fcntl(sock, F_SETFL, flags | O_NONBLOCK);

    this->can_socket_ = sock;

    // Allocate motor data buffers
    int n = this->params.Get<int>("num_of_dofs");
    this->can_motor_q_.resize(n, 0.0f);
    this->can_motor_dq_.resize(n, 0.0f);
    this->can_motor_tau_.resize(n, 0.0f);

    // IMU CAN buffers (fallback)
    this->can_imu_quat_ = {1.0f, 0.0f, 0.0f, 0.0f};
    this->can_imu_gyro_ = {0.0f, 0.0f, 0.0f};
    this->can_imu_acc_  = {0.0f, 0.0f, 0.0f};

    std::cout << LOGGER::SUCCESS << "CAN interface " << ifname << " initialized." << std::endl;
    return true;
}

void RL_Real::SendMotorCmd(int motor_index, float q, float dq, float kp, float kd, float tau)
{
    // ================================================================
    //  TODO: Fill in your CAN protocol here.
    //
    //  Example (pseudocode, adjust to your actual protocol):
    //
    //    struct can_frame frame;
    //    frame.can_id = motor_can_ids[motor_index];   // e.g. 0x200 + motor_index
    //    frame.can_dlc = 8;
    //
    //    int16_t pos_int = static_cast<int16_t>(q  * pos_scale);  // rad → encoder counts
    //    int16_t vel_int = static_cast<int16_t>(dq * vel_scale);
    //    int16_t kp_int  = static_cast<int16_t>(kp * kp_scale);
    //    int16_t kd_int  = static_cast<int16_t>(kd * kd_scale);
    //
    //    // Big-endian packing
    //    frame.data[0] = (pos_int >> 8) & 0xFF;
    //    frame.data[1] =  pos_int       & 0xFF;
    //    frame.data[2] = (vel_int >> 8) & 0xFF;
    //    frame.data[3] =  vel_int       & 0xFF;
    //    frame.data[4] = (kp_int  >> 8) & 0xFF;
    //    frame.data[5] =  kp_int        & 0xFF;
    //    frame.data[6] = (kd_int  >> 8) & 0xFF;
    //    frame.data[7] =  kd_int        & 0xFF;
    //
    //    if (write(this->can_socket_, &frame, sizeof(frame)) != sizeof(frame))
    //        std::cout << LOGGER::ERROR << "CAN write failed" << std::endl;
    //
    // ================================================================
    (void)motor_index; (void)q; (void)dq; (void)kp; (void)kd; (void)tau;
}

void RL_Real::RecvMotorState()
{
    // ================================================================
    //  TODO: Fill in your CAN protocol here.
    //
    //  Read all available CAN frames (non-blocking) and parse motor
    //  state data: position [rad], velocity [rad/s], torque [Nm].
    //
    //  Update: can_motor_q_[motor_index], can_motor_dq_[motor_index],
    //          can_motor_tau_[motor_index]
    //
    //  Example:
    //
    //    struct can_frame frame;
    //    while (read(this->can_socket_, &frame, sizeof(frame)) == sizeof(frame))
    //    {
    //        int motor_index = frame.can_id - 0x300;  // adjust to your ID scheme
    //        if (motor_index < 0 || motor_index >= num_dofs) continue;
    //
    //        int16_t pos = (frame.data[0] << 8) | frame.data[1];
    //        int16_t vel = (frame.data[2] << 8) | frame.data[3];
    //        int16_t tau_raw = (frame.data[4] << 8) | frame.data[5];
    //
    //        can_motor_q_[motor_index]   = pos * pos_to_rad;
    //        can_motor_dq_[motor_index]  = vel * vel_to_rad_s;
    //        can_motor_tau_[motor_index] = tau_raw * tau_scale;
    //    }
    //
    // ================================================================
}

void RL_Real::RecvIMUFromCAN()
{
    // Optional: parse IMU data from CAN frames if your IMU is on the CAN bus.
    // Update: can_imu_quat_, can_imu_gyro_, can_imu_acc_
}

// ============================================================================
// IMU (USB Serial)
// ============================================================================

bool RL_Real::IMUInit(const std::string &device, int baud)
{
    this->imu_fd_ = open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (this->imu_fd_ < 0)
    {
        std::cout << LOGGER::WARNING << "Cannot open IMU device " << device
                  << ": " << std::strerror(errno) << std::endl;
        return false;
    }

    struct termios tty;
    std::memset(&tty, 0, sizeof(tty));
    if (tcgetattr(this->imu_fd_, &tty) != 0)
    {
        std::cout << LOGGER::ERROR << "tcgetattr failed: " << std::strerror(errno) << std::endl;
        close(this->imu_fd_); this->imu_fd_ = -1;
        return false;
    }

    // Set baud rate
    speed_t speed;
    switch (baud)
    {
        case 9600:    speed = B9600;    break;
        case 19200:   speed = B19200;   break;
        case 38400:   speed = B38400;   break;
        case 57600:   speed = B57600;   break;
        case 115200:  speed = B115200;  break;
        case 230400:  speed = B230400;  break;
        case 460800:  speed = B460800;  break;
        case 921600:  speed = B921600;  break;
        default:
            std::cout << LOGGER::ERROR << "Unsupported baud rate: " << baud << std::endl;
            close(this->imu_fd_); this->imu_fd_ = -1;
            return false;
    }
    cfsetospeed(&tty, speed);
    cfsetispeed(&tty, speed);

    // 8N1, no flow control
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |=  CS8;
    tty.c_cflag &= ~CRTSCTS;
    tty.c_cflag |=  CREAD | CLOCAL;

    tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    tty.c_iflag &= ~(IXON | IXOFF | IXANY | ICRNL | INLCR);
    tty.c_oflag &= ~OPOST;

    // Read timeout: 0.1 s
    tty.c_cc[VMIN]  = 0;
    tty.c_cc[VTIME] = 1;

    tcsetattr(this->imu_fd_, TCSANOW, &tty);

    // Initialize IMU buffers
    this->imu_quat_ = {1.0f, 0.0f, 0.0f, 0.0f};
    this->imu_gyro_ = {0.0f, 0.0f, 0.0f};
    this->imu_acc_  = {0.0f, 0.0f, 0.0f};

    std::cout << LOGGER::SUCCESS << "IMU serial " << device << " @ " << baud << " baud" << std::endl;
    return true;
}

void RL_Real::ReadIMUSerial()
{
    if (this->imu_fd_ < 0) return;

    // ================================================================
    //  TODO: Fill in your IMU serial protocol here.
    //
    //  Read raw bytes from imu_fd_ and parse into quaternion [w,x,y,z],
    //  gyroscope [gx,gy,gz], and accelerometer [ax,ay,az].
    //
    //  Update: imu_quat_, imu_gyro_, imu_acc_  (protected by imu_mutex_)
    //
    //  Example for a simple binary protocol:
    //
    //    uint8_t buf[64];
    //    int n = read(this->imu_fd_, buf, sizeof(buf));
    //    if (n < 0) return;
    //    // Parse buf... fill imu_quat_, imu_gyro_, imu_acc_
    //
    // ================================================================
}

// ============================================================================
// Joystick
// ============================================================================

void RL_Real::SetupJoystick(const std::string &device, int bits)
{
    this->sys_js_ = std::make_unique<Joystick>(device);
    if (!this->sys_js_->isFound())
    {
        std::cout << LOGGER::WARNING << "Joystick not found at " << device
                  << ". Keyboard-only mode." << std::endl;
        return;
    }
    this->sys_js_max_value_ = (1 << (bits - 1));
    std::cout << LOGGER::SUCCESS << "Joystick found at " << device << std::endl;
}

void RL_Real::GetJoystick()
{
    if (!this->sys_js_) return;

    // Clear edge-triggered flags from last poll
    for (int i = 0; i < 20; ++i)
    {
        this->sys_js_button_[i].on_press   = false;
        this->sys_js_button_[i].on_release = false;
    }

    while (this->sys_js_->sample(&this->sys_js_event_))
    {
        if (this->sys_js_event_.isButton())
        {
            int num = this->sys_js_event_.number;
            if (num < 20)
                this->sys_js_button_[num].update(this->sys_js_event_.value);
        }
        else if (this->sys_js_event_.isAxis())
        {
            int num = this->sys_js_event_.number;
            if (num >= 10) continue;
            double norm = double(this->sys_js_event_.value) / this->sys_js_max_value_;
            if (std::abs(norm) < this->axis_deadzone_)
                this->sys_js_axis_[num] = 0;
            else
                this->sys_js_axis_[num] = this->sys_js_event_.value;
        }
    }

    // --- Button → Gamepad mapping ---
    // Standard Xbox-style mapping. Adjust button indices if your controller differs.
    if (this->sys_js_button_[0].on_press)  this->control.SetGamepad(Input::Gamepad::A);
    if (this->sys_js_button_[1].on_press)  this->control.SetGamepad(Input::Gamepad::B);
    if (this->sys_js_button_[2].on_press)  this->control.SetGamepad(Input::Gamepad::X);
    if (this->sys_js_button_[3].on_press)  this->control.SetGamepad(Input::Gamepad::Y);
    if (this->sys_js_button_[4].on_press)  this->control.SetGamepad(Input::Gamepad::LB);
    if (this->sys_js_button_[5].on_press)  this->control.SetGamepad(Input::Gamepad::RB);
    if (this->sys_js_button_[9].on_press)  this->control.SetGamepad(Input::Gamepad::LStick);
    if (this->sys_js_button_[10].on_press) this->control.SetGamepad(Input::Gamepad::RStick);

    // D-Pad (mapped to axis 6=horizontal, 7=vertical on many controllers)
    if (this->sys_js_axis_[7] < 0) this->control.SetGamepad(Input::Gamepad::DPadUp);
    if (this->sys_js_axis_[7] > 0) this->control.SetGamepad(Input::Gamepad::DPadDown);
    if (this->sys_js_axis_[6] > 0) this->control.SetGamepad(Input::Gamepad::DPadLeft);
    if (this->sys_js_axis_[6] < 0) this->control.SetGamepad(Input::Gamepad::DPadRight);

    // --- Combination buttons ---
    if (this->sys_js_button_[4].pressed && this->sys_js_button_[0].on_press)  this->control.SetGamepad(Input::Gamepad::LB_A);
    if (this->sys_js_button_[4].pressed && this->sys_js_button_[1].on_press)  this->control.SetGamepad(Input::Gamepad::LB_B);
    if (this->sys_js_button_[4].pressed && this->sys_js_button_[2].on_press)  this->control.SetGamepad(Input::Gamepad::LB_X);
    if (this->sys_js_button_[4].pressed && this->sys_js_button_[3].on_press)  this->control.SetGamepad(Input::Gamepad::LB_Y);
    if (this->sys_js_button_[5].pressed && this->sys_js_button_[0].on_press)  this->control.SetGamepad(Input::Gamepad::RB_A);
    if (this->sys_js_button_[5].pressed && this->sys_js_button_[1].on_press)  this->control.SetGamepad(Input::Gamepad::RB_B);
    if (this->sys_js_button_[5].pressed && this->sys_js_button_[2].on_press)  this->control.SetGamepad(Input::Gamepad::RB_X);
    if (this->sys_js_button_[5].pressed && this->sys_js_button_[3].on_press)  this->control.SetGamepad(Input::Gamepad::RB_Y);
    if (this->sys_js_button_[4].pressed && this->sys_js_button_[5].on_press)  this->control.SetGamepad(Input::Gamepad::LB_RB);

    // --- Axis → velocity command ---
    float ly = -float(this->sys_js_axis_[1]) / float(this->sys_js_max_value_);   // left stick Y → forward
    float lx = -float(this->sys_js_axis_[0]) / float(this->sys_js_max_value_);   // left stick X → lateral
    float rx = -float(this->sys_js_axis_[3]) / float(this->sys_js_max_value_);   // right stick X → yaw

    // Deadzone check
    bool active = (std::abs(ly) > this->axis_deadzone_ ||
                   std::abs(lx) > this->axis_deadzone_ ||
                   std::abs(rx) > this->axis_deadzone_);

    if (active)
    {
        this->control.x   = ly;
        this->control.y   = lx;
        this->control.yaw = rx;
        this->sys_js_active_ = true;
    }
    else if (this->sys_js_active_)
    {
        this->control.x   = 0.0f;
        this->control.y   = 0.0f;
        this->control.yaw = 0.0f;
        this->sys_js_active_ = false;
    }
}

// ============================================================================
// RL Interface
// ============================================================================

void RL_Real::GetState(RobotState<float> *state)
{
    // ---- Joystick ----
    this->GetJoystick();

    // ---- Read motors from CAN ----
    this->RecvMotorState();
    auto jm = this->params.Get<std::vector<int>>("joint_mapping");
    int n   = this->params.Get<int>("num_of_dofs");
    for (int i = 0; i < n; ++i)
    {
        state->motor_state.q[i]       = this->can_motor_q_[i];
        state->motor_state.dq[i]      = this->can_motor_dq_[i];
        state->motor_state.tau_est[i] = this->can_motor_tau_[i];
    }

    // ---- Read IMU ----
    {
        std::lock_guard<std::mutex> lock(this->imu_mutex_);
        state->imu.quaternion[0] = this->imu_quat_[0];  // w
        state->imu.quaternion[1] = this->imu_quat_[1];  // x
        state->imu.quaternion[2] = this->imu_quat_[2];  // y
        state->imu.quaternion[3] = this->imu_quat_[3];  // z
        for (int i = 0; i < 3; ++i)
        {
            state->imu.gyroscope[i]     = this->imu_gyro_[i];
            state->imu.accelerometer[i] = this->imu_acc_[i];
        }
    }
}

void RL_Real::SetCommand(const RobotCommand<float> *command)
{
    int n = this->params.Get<int>("num_of_dofs");
    for (int i = 0; i < n; ++i)
    {
        this->SendMotorCmd(
            i,
            command->motor_command.q[i],
            command->motor_command.dq[i],
            command->motor_command.kp[i],
            command->motor_command.kd[i],
            command->motor_command.tau[i]
        );
    }
}

std::vector<float> RL_Real::Forward()
{
    std::unique_lock<std::mutex> lock(this->model_mutex, std::try_to_lock);
    if (!lock.owns_lock())
    {
        std::cout << LOGGER::WARNING << "Model busy, using previous actions" << std::endl;
        return this->obs.actions;
    }

    std::vector<float> clamped_obs = this->ComputeObservation();
    std::vector<float> actions;

    if (!this->params.Get<std::vector<int>>("observations_history").empty())
    {
        this->history_obs_buf.insert(clamped_obs);
        this->history_obs = this->history_obs_buf.get_obs_vec(
            this->params.Get<std::vector<int>>("observations_history"));
        actions = this->model->forward({this->history_obs});
    }
    else
    {
        actions = this->model->forward({clamped_obs});
    }

    auto lower = this->params.Get<std::vector<float>>("clip_actions_lower");
    auto upper = this->params.Get<std::vector<float>>("clip_actions_upper");
    if (!lower.empty() && !upper.empty())
        return clamp(actions, lower, upper);

    return actions;
}

void RL_Real::RunModel()
{
    if (!this->rl_init_done) return;

    this->motiontime += 1;
    this->episode_length_buf += 1;

    this->obs.ang_vel    = this->robot_state.imu.gyroscope;
    this->obs.commands   = {this->control.x, this->control.y, this->control.yaw};

#if defined(USE_ROS1) && defined(USE_ROS)
    if (this->control.navigation_mode)
        this->obs.commands = {(float)this->cmd_vel_.linear.x,
                              (float)this->cmd_vel_.linear.y,
                              (float)this->cmd_vel_.angular.z};
#elif defined(USE_ROS2) && defined(USE_ROS)
    if (this->control.navigation_mode)
        this->obs.commands = {(float)this->cmd_vel_.linear.x,
                              (float)this->cmd_vel_.linear.y,
                              (float)this->cmd_vel_.angular.z};
#endif

    this->obs.base_quat = this->robot_state.imu.quaternion;
    this->obs.dof_pos   = this->robot_state.motor_state.q;
    this->obs.dof_vel   = this->robot_state.motor_state.dq;

    this->obs.actions = this->Forward();
    this->ComputeOutput(this->obs.actions,
                        this->output_dof_pos,
                        this->output_dof_vel,
                        this->output_dof_tau);

    if (!this->output_dof_pos.empty()) this->output_dof_pos_queue.push(this->output_dof_pos);
    if (!this->output_dof_vel.empty()) this->output_dof_vel_queue.push(this->output_dof_vel);
    if (!this->output_dof_tau.empty()) this->output_dof_tau_queue.push(this->output_dof_tau);

#ifdef CSV_LOGGER
    std::vector<float> tau_est = this->robot_state.motor_state.tau_est;
    this->CSVLogger(this->output_dof_tau, tau_est, this->obs.dof_pos, this->output_dof_pos, this->obs.dof_vel);
#endif
}

void RL_Real::RobotControl()
{
    this->GetState(&this->robot_state);
    this->StateController(&this->robot_state, &this->robot_command);
    this->control.ClearInput();
    this->SetCommand(&this->robot_command);
}

// ============================================================================
// Optional: Plot
// ============================================================================
#ifdef PLOT
void RL_Real::Plot()
{
    this->plot_t_.erase(this->plot_t_.begin());
    this->plot_t_.push_back(this->motiontime);
    plt::cla();
    plt::clf();
    int n = this->params.Get<int>("num_of_dofs");
    for (int i = 0; i < n; ++i)
    {
        this->plot_real_joint_pos_[i].erase(this->plot_real_joint_pos_[i].begin());
        this->plot_target_joint_pos_[i].erase(this->plot_target_joint_pos_[i].begin());
        this->plot_real_joint_pos_[i].push_back(this->robot_state.motor_state.q[i]);
        this->plot_target_joint_pos_[i].push_back(this->robot_command.motor_command.q[i]);
        plt::subplot(n, 1, i + 1);
        plt::named_plot("real",   this->plot_t_, this->plot_real_joint_pos_[i],   "r");
        plt::named_plot("target", this->plot_t_, this->plot_target_joint_pos_[i], "b");
        plt::xlim(this->plot_t_.front(), this->plot_t_.back());
    }
    plt::pause(0.0001);
}
#endif

// ============================================================================
// Optional: ROS2 cmd_vel callback
// ============================================================================
#if defined(USE_ROS1) && defined(USE_ROS)
void RL_Real::CmdvelCallback(const geometry_msgs::Twist::ConstPtr &msg)
{
    this->cmd_vel_ = *msg;
}
#elif defined(USE_ROS2) && defined(USE_ROS)
void RL_Real::CmdvelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
    this->cmd_vel_ = *msg;
}
#endif

// ============================================================================
// Signal handler & main
// ============================================================================
#if defined(USE_ROS1) && defined(USE_ROS)
void signalHandler(int signum)
{
    ros::shutdown();
    exit(0);
}
#else  // CMAKE or ROS2
volatile sig_atomic_t g_shutdown_requested = 0;
void signalHandler(int signum)
{
    std::cout << LOGGER::INFO << "Received signal " << signum << ", shutting down..." << std::endl;
    g_shutdown_requested = 1;
}
#endif

int main(int argc, char **argv)
{
#if defined(USE_ROS1) && defined(USE_ROS)
    signal(SIGINT, signalHandler);
    ros::init(argc, argv, "rl_real_dog2");
    RL_Real rl_sar(argc, argv);
    ros::spin();
#elif defined(USE_ROS2) && defined(USE_ROS)
    rclcpp::init(argc, argv);
    auto rl_sar = std::make_shared<RL_Real>(argc, argv);
    rclcpp::spin(rl_sar->ros2_node);
    rclcpp::shutdown();
#else  // CMAKE — no ROS
    signal(SIGINT, signalHandler);
    RL_Real rl_sar(argc, argv);
    while (!g_shutdown_requested) { sleep(1); }
    std::cout << LOGGER::INFO << "Exiting..." << std::endl;
#endif
    return 0;
}
