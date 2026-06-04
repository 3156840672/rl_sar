#ifndef IOROS_LZ_H
#define IOROS_LZ_H
#include <rclcpp/rclcpp.hpp>
#include "interface/KeyBoard.h"
#include "interface/WirelessHandle.h"
#include "interface/IOInterface.h"
#include <motor_ros/msg/command.hpp>
#include <motor_ros/msg/state.hpp>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <cmath>
#include <sensor_msgs/msg/imu.hpp>
#include <string>
class IOROS_lz : public IOInterface{
public:
    IOROS_lz();
    void sendRecv(LowlevelCmd *cmd, LowlevelState *state);
    void send(LowlevelCmd *cmd);
    void recv(LowlevelState *state);
    rclcpp::Node::SharedPtr node_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<motor_ros::msg::State>::SharedPtr servo_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr barrier_sub_;
#ifdef CONTEST_TYPE_SPEED
    rclcpp::TimerBase::SharedPtr check_timer_;
    rclcpp::Time last_received_;
    bool is_receiving_ = false;
#endif
    rclcpp::Publisher<motor_ros::msg::Command>::SharedPtr servo_pub_;
    std::shared_ptr<tf2_ros::Buffer> tfBuffer;
    std::shared_ptr<tf2_ros::TransformListener> tfListener;
    LowlevelCmd _lowCmd;
    LowlevelState _lowState;
    double walk_x = 0;
    double walk_yaw = 0;
    std::string Label ="Tag36h11_";
    int Label_num=10;
    int slope=1;
    int Vertical_bar=10;

    bool tf_take_over=false;
    Eigen::Vector3d quat_rotate_inverse(const Eigen::Vector4d& q, const Eigen::Vector3d& v);
    void printTransform(const std::string& target,
                   const geometry_msgs::msg::TransformStamped& transform);
    ~IOROS_lz();
public:
    void initRecv();
    void initSend();
    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);
    void MotorStateCallback(const motor_ros::msg::State::SharedPtr msg);
    void quaternionToEuler(const geometry_msgs::msg::Quaternion& q,
                      double& roll, double& pitch, double& yaw);
    double rad2deg(double rad);
    void RosShutDown(int sig);
    void checkConnection();
    void Barrier_error_radar(const geometry_msgs::msg::Twist::SharedPtr msg);

    int new_id[16]={4, 5, 6, 0, 1, 2, 12, 13, 14, 8, 9, 10, 7, 3, 15, 11};
    int new_id2[16]={3, 4, 5, 12, 0, 1, 2, 13,  9, 10, 11, 15,6, 7, 8, 14};
};

#endif
