/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 *
 * rl_real_dog2.hpp - Real robot driver for custom Dog2 quadruped.
 *
 * Hardware interface:
 *   - Motors: SocketCAN (via USB-to-CAN adapter, e.g. can0)
 *   - IMU:    USB serial (e.g. /dev/ttyUSB0)
 *   - Joystick: Linux joystick (/dev/input/js0)
 *
 * CAN protocol and IMU protocol are configurable via YAML.
 * See docstrings on SendMotorCmd() and RecvMotorState() for details.
 */

#ifndef RL_REAL_DOG2_HPP
#define RL_REAL_DOG2_HPP

// #define PLOT
// #define CSV_LOGGER
// #define USE_ROS

#include "rl_sdk.hpp"
#include "observation_buffer.hpp"
#include "inference_runtime.hpp"
#include "loop.hpp"
#include "fsm_dog2.hpp"

#include <csignal>
#include <string>
#include <vector>
#include <cstring>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <mutex>
#include <thread>

// SocketCAN
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <sys/select.h>

// Joystick
#include "joystick.hh"

// Optional ROS2
#if defined(USE_ROS1) && defined(USE_ROS)
#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#elif defined(USE_ROS2) && defined(USE_ROS)
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#endif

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
/// @details Communication: SocketCAN for motors, serial for IMU, Linux joystick for control.
class RL_Real : public RL
{
public:
    /// @param argc Standard argc from main()
    /// @param argv argv[1] = CAN interface name (e.g. "can0")
    ///             argv[2] = IMU serial device (e.g. "/dev/ttyUSB0", optional, default "/dev/ttyUSB0")
    RL_Real(int argc, char **argv);
    ~RL_Real();

#if defined(USE_ROS2) && defined(USE_ROS)
    std::shared_ptr<rclcpp::Node> ros2_node;
#endif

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
    // CAN communication
    // ========================================================================
    int can_socket_;             ///< Raw CAN socket file descriptor
    std::string can_ifname_;     ///< CAN interface name ("can0")

    /// @brief Open and bind a raw CAN socket on @p ifname.
    /// @return true on success.
    bool CanInit(const std::string &ifname);

    /// @brief Send one motor PD command over CAN.
    /// @details Fill in your CAN protocol here.
    /// @param motor_index  Motor index in joint_mapping order (0..num_dofs-1)
    /// @param q            Desired joint position [rad]
    /// @param dq           Desired joint velocity [rad/s]
    /// @param kp           Position gain
    /// @param kd           Velocity gain
    /// @param tau          Feed-forward torque [Nm]
    void SendMotorCmd(int motor_index, float q, float dq, float kp, float kd, float tau);

    /// @brief Receive all motor state frames (non-blocking, one pass).
    /// @details Fill in your CAN protocol here.
    /// Updates can_motor_q_, can_motor_dq_, can_motor_tau_ internal buffers.
    void RecvMotorState();

    /// @brief Receive IMU data frame from CAN (if IMU is on CAN bus).
    /// @details Use this ONLY if IMU is on CAN. Otherwise use ReadIMUSerial().
    void RecvIMUFromCAN();

    // CAN-received motor data buffers (indexed by joint_mapping order)
    std::vector<float> can_motor_q_;
    std::vector<float> can_motor_dq_;
    std::vector<float> can_motor_tau_;

    // IMU data from CAN (fallback if IMU is on CAN bus)
    std::vector<float> can_imu_quat_;
    std::vector<float> can_imu_gyro_;
    std::vector<float> can_imu_acc_;

    // ========================================================================
    // IMU (USB serial)
    // ========================================================================
    int imu_fd_;                    ///< Serial port file descriptor (-1 if not used)
    std::string imu_device_;        ///< Serial device path (e.g. "/dev/ttyUSB0")
    int imu_baud_;                  ///< Baud rate (default 115200)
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

    /// @brief Open the Linux joystick device.
    void SetupJoystick(const std::string &device, int bits);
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
    // Optional ROS2
    // ========================================================================
#if defined(USE_ROS1) && defined(USE_ROS)
    geometry_msgs::Twist cmd_vel_;
    ros::Subscriber cmd_vel_subscriber_;
    void CmdvelCallback(const geometry_msgs::Twist::ConstPtr &msg);
#elif defined(USE_ROS2) && defined(USE_ROS)
    geometry_msgs::msg::Twist cmd_vel_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscriber_;
    void CmdvelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
#endif
};

#endif // RL_REAL_DOG2_HPP
