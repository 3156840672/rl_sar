/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 *
 * rl_real_dog2.hpp - Real robot driver for custom Dog2 quadruped.
 *
 * Hardware interface:
 *   - Motors:  ROS2 topic via motor_node (DM8009 motors over CAN)
 *              Subscribe: /dm_states  (motor_ros::msg::State)
 *              Publish:   /dm_cmd     (motor_ros::msg::Command)
 *   - IMU:     USB serial (DM-IMU-L1, e.g. /dev/ttyACM0 @ 921600)
 *   - Joystick: Linux joystick (/dev/input/js0)
 */

#ifndef RL_REAL_DOG2_HPP
#define RL_REAL_DOG2_HPP

// #define PLOT
// #define CSV_LOGGER

#include "rl_sdk.hpp"
#include "observation_buffer.hpp"
#include "inference_runtime.hpp"
#include "loop.hpp"
#include "fsm_dog2.hpp"

#include <csignal>
#include <string>
#include <vector>
#include <array>
#include <cstring>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <mutex>
#include <thread>
#include <algorithm>

// ROS2
#include <rclcpp/rclcpp.hpp>
#include <motor_ros/msg/command.hpp>
#include <motor_ros/msg/state.hpp>

// Joystick
#include "joystick.hh"

// Optional plotting
#ifdef PLOT
#include "matplotlibcpp.h"
namespace plt = matplotlibcpp;
#endif

/// @brief Tracks press/release edge-detection for joystick buttons.
class Button
{
public:
    Button() {}

    void update(bool state)
    {
        on_press = state ? state != pressed : false;
        on_release = state ? false : state != pressed;
        pressed = state;
    }

    bool pressed = false;
    bool on_press = false;
    bool on_release = false;
};

/// @brief Real robot driver for Dog2.
/// @details Motors via ROS2 /dm_cmd, state from /dm_states. IMU via serial. Joystick via Linux input.
class RL_Real : public RL
{
public:
    /// @param argc/argv from main()
    RL_Real();
    ~RL_Real();

    rclcpp::Node::SharedPtr ros2_node;

    // Motor pub/sub (public so main() can init)
    rclcpp::Publisher<motor_ros::msg::Command>::SharedPtr motor_cmd_pub_;
    rclcpp::Subscription<motor_ros::msg::State>::SharedPtr motor_state_sub_;
    void MotorStateCallback(const motor_ros::msg::State::SharedPtr msg);
    void SetupJoystick(const std::string &device, int bits);

private:
    // ========================================================================
    // RL interface (pure virtual overrides from RL base)
    // ========================================================================
    std::vector<float> Forward() override;
    void GetState(RobotState<float> *state) override;
    void SetCommand(const RobotCommand<float> *command) override;
    void RunModel();
    void RobotControl();

    // ========================================================================
    // ROS2 motor communication (sub/pub declared in public section above)
    // ========================================================================
    std::vector<float> motor_pos_;      ///< joint positions [rad]
    std::vector<float> motor_vel_;      ///< joint velocities [rad/s]
    std::vector<float> motor_tau_;      ///< joint torques [Nm]
    std::mutex motor_mutex_;

    // ========================================================================
    // IMU (USB serial — DM IMU protocol)
    // ========================================================================
    int imu_fd_;                    ///< Serial port file descriptor (-1 if not used)
    std::string imu_device_;        ///< Serial device path (e.g. "/dev/ttyACM0")
    int imu_baud_;                  ///< Baud rate (default 921600)
    std::vector<uint8_t> imu_buf_;  ///< Serial receive buffer
    std::vector<float> imu_rpy_;    ///< [roll_deg, pitch_deg, yaw_deg] from RID=1
    std::vector<float> imu_quat_;   ///< [w, x, y, z]
    std::vector<float> imu_gyro_;   ///< [gx, gy, gz]
    std::vector<float> imu_acc_;    ///< [ax, ay, az]
    std::mutex imu_mutex_;          ///< Protects IMU data

    /// @brief Open and configure the IMU serial port.
    /// @return true on success.
    bool IMUInit(const std::string &device, int baud);

    /// @brief Read and parse one frame from the IMU serial port.
    /// @details Fill in your IMU protocol here (binary or text parsing).
    void ReadIMUSerial();

    // ========================================================================
    // Joystick
    // ========================================================================
    std::unique_ptr<Joystick> sys_js_;
    JoystickEvent sys_js_event_;
    Button sys_js_button_[20];
    int sys_js_axis_[10] = {0};
    bool sys_js_active_ = false;
    float axis_deadzone_ = 0.05f;
    int sys_js_max_value_ = (1 << (16 - 1));

    /// @brief Poll joystick events and update button/axis state.
    void GetJoystick();

    // ========================================================================
    // Loops
    // ========================================================================
    std::shared_ptr<LoopFunc> loop_keyboard;
    std::shared_ptr<LoopFunc> loop_control;
    std::shared_ptr<LoopFunc> loop_rl;
    std::shared_ptr<LoopFunc> loop_imu;
#ifdef PLOT
    std::shared_ptr<LoopFunc> loop_plot;
    const int plot_size_ = 100;
    std::vector<int> plot_t_;
    std::vector<std::vector<float>> plot_real_joint_pos_, plot_target_joint_pos_;
    void Plot();
#endif

    // ========================================================================
    // Debug CSV
    // ========================================================================
#ifdef CSV_LOGGER
    std::string csv_obs_filename_;
    void CSVLoggerObs();
#endif
};

#endif // RL_REAL_DOG2_HPP
