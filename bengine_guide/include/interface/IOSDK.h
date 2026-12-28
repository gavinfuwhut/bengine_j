
#ifndef IOSDK_H
#define IOSDK_H

#include "ros/ros.h"
#include "interface/IOInterface.h"
#include "bengine_legged_msgs/LowCmd.h"
#include "bengine_legged_msgs/LowState.h"
#include "bengine_legged_msgs/MotorCmd.h"
#include "bengine_legged_msgs/MotorState.h"
#include <sensor_msgs/Imu.h>

#ifdef COMPILE_WITH_MOVE_BASE
    #include <ros/ros.h>
    #include <ros/time.h>
    #include <sensor_msgs/JointState.h>
#endif  // COMPILE_WITH_MOVE_BASE


class IOSDK : public IOInterface{
public:
IOSDK();
~IOSDK();
void sendRecv(const LowlevelCmd *cmd, LowlevelState *state);

private:
void sendCmd(const LowlevelCmd *cmd);
void recvState(LowlevelState *state);
ros::NodeHandle _nm;
ros::Subscriber _servo_sub, _imu_sub;
ros::Publisher _servo_pub;
bengine_legged_msgs::LowCmd _lowCmd;
bengine_legged_msgs::LowState _lowState;
bengine_legged_msgs::LowState _lowState_;

//为了便于计算需要把初始电机状态进行处理
void change_state();                        //处理接收到的电机数据
void change_cmd();                          //处理发送数据
void s_transition(bengine_legged_msgs::MotorState& Mstate);
void c_transition(bengine_legged_msgs::MotorCmd& Mcmd);

//repeated functions for multi-thread
void initRecv();
void initSend();

//Callback functions for ROS
void imuCallback(const sensor_msgs::Imu & msg);

void LegcontrolCallback(const bengine_legged_msgs::LowState & msg);


#ifdef COMPILE_WITH_MOVE_BASE
    ros::NodeHandle _nh;
    ros::Publisher _pub;
    sensor_msgs::JointState _joint_state;
#endif  // COMPILE_WITH_MOVE_BASE
};

#endif  // IOSDK_H