#ifdef COMPILE_WITH_REAL_ROBOT

#include "interface/IOSDK.h"
#include <stdio.h>
#include "interface/KeyBoard.h"
#include <iostream>
#include <unistd.h>
#include <csignal>

void RosShutDown(int sig){
	ROS_INFO("ROS interface shutting down!");
	ros::shutdown();
}

IOSDK::IOSDK(){
    std::cout << "The control interface for real robot" << std::endl;
    // start subscriber
    initRecv();
    ros::AsyncSpinner subSpinner(2); // one threads
    subSpinner.start();
    usleep(300000);     //wait for subscribers start
    // initialize publisher
    initSend();   
    signal(SIGINT, RosShutDown);
    // std::cout << "The control interfac" << std::endl;
    cmdPanel = new KeyBoard();

#ifdef COMPILE_WITH_MOVE_BASE
    _pub = _nh.advertise<sensor_msgs::JointState>("/realRobot/joint_states", 20);
    _joint_state.name.resize(12);
    _joint_state.position.resize(12);
    _joint_state.velocity.resize(12);
    _joint_state.effort.resize(12);
#endif  // COMPILE_WITH_MOVE_BASE
}

IOSDK::~IOSDK(){
    delete cmdPanel;
    ros::shutdown();
}

void IOSDK::sendRecv(const LowlevelCmd *cmd, LowlevelState *state){
    sendCmd(cmd);
    recvState(state);

    state->userCmd = cmdPanel->getUserCmd();
    state->userValue = cmdPanel->getUserValue();
    state->Vmc_pd = cmdPanel->getVpd();
}

void IOSDK::sendCmd(const LowlevelCmd *lowCmd){
    for(int i(0); i < 12; ++i){
        _lowCmd.motorCmd[i].position = lowCmd->motorCmd[i].position;
        _lowCmd.motorCmd[i].velocity  = lowCmd->motorCmd[i].velocity;
        _lowCmd.motorCmd[i].torque = lowCmd->motorCmd[i].torque;
        _lowCmd.motorCmd[i].Kd = lowCmd->motorCmd[i].Kd;
        _lowCmd.motorCmd[i].Kp = lowCmd->motorCmd[i].Kp;
    }
    change_cmd();

    _lowCmd.Flag = 1;
    _servo_pub.publish(_lowCmd);
    ros::spinOnce();
}

void IOSDK::recvState(LowlevelState *state){
    change_state();
    for(int i(0); i < 12; ++i){
        state->motorState[i].position = _lowState_.motorState[i].position;
        state->motorState[i].velocity = _lowState_.motorState[i].velocity;
        state->motorState[i].torque = _lowState_.motorState[i].torque;
    }
    for(int i(0); i < 3; ++i){
        state->imu.quaternion[i] = _lowState_.imu.quaternion[i];
        state->imu.accelerometer[i] = _lowState_.imu.acceleration[i];
        state->imu.gyroscope[i] = _lowState_.imu.gyroscope[i];
    }
    state->imu.quaternion[3] = _lowState_.imu.quaternion[3];
}
/*****************************************************************************************************/
/****************      ***为了便于计算数据接收和发送之前需进一步处理***      ************************/
/*****************************************************************************************************/
void IOSDK::change_state()
{
    _lowState_ = _lowState;
    s_transition(_lowState_.motorState[0]);
    s_transition(_lowState_.motorState[3]);
    s_transition(_lowState_.motorState[4]);
    s_transition(_lowState_.motorState[5]);
    s_transition(_lowState_.motorState[10]);
    s_transition(_lowState_.motorState[11]);
    for(int i=0; i<4; i++){
        _lowState_.motorState[i*3+1].position = _lowState_.motorState[i*3+1].position+M_PI/2-M_PI/6;
        _lowState_.motorState[i*3+2].position = _lowState_.motorState[i*3+2].position-M_PI+M_PI/6;
    }
}

void IOSDK::change_cmd()
{
    for(int i=0; i<4; i++){
        _lowCmd.motorCmd[i*3+1].position = _lowCmd.motorCmd[i*3+1].position-M_PI/2+M_PI/6;
        _lowCmd.motorCmd[i*3+2].position = _lowCmd.motorCmd[i*3+2].position+M_PI-M_PI/6;
    }
    c_transition(_lowCmd.motorCmd[0]);
    c_transition(_lowCmd.motorCmd[3]);
    c_transition(_lowCmd.motorCmd[4]);
    c_transition(_lowCmd.motorCmd[5]);
    c_transition(_lowCmd.motorCmd[10]);
    c_transition(_lowCmd.motorCmd[11]);
    
}

void IOSDK::s_transition(bengine_legged_msgs::MotorState& Mstate)
{
    Mstate.position = -Mstate.position;
    Mstate.velocity = -Mstate.velocity;
    Mstate.torque = -Mstate.torque;
}

void IOSDK::c_transition(bengine_legged_msgs::MotorCmd& Mcmd)
{
    Mcmd.position = -Mcmd.position;
    Mcmd.velocity = -Mcmd.velocity;
    Mcmd.torque = -Mcmd.torque;
}
/*****************************************************************************************************/
/**************************          ***初始化***             ************************/
/*****************************************************************************************************/
void IOSDK::initSend(){

    _servo_pub = _nm.advertise<bengine_legged_msgs::LowCmd>("/Bengine/Leg_controller/command", 1);
}

void IOSDK::initRecv(){
    _imu_sub = _nm.subscribe("/imu", 1, &IOSDK::imuCallback, this);

    _servo_sub = _nm.subscribe("/Bengine/Leg_controller/state", 1, &IOSDK::LegcontrolCallback, this);
    

}

void IOSDK::imuCallback(const sensor_msgs::Imu & msg)
{ 
    _lowState.imu.quaternion[0] = msg.orientation.w;
    _lowState.imu.quaternion[1] = msg.orientation.x;
    _lowState.imu.quaternion[2] = msg.orientation.y;
    _lowState.imu.quaternion[3] = msg.orientation.z;

    _lowState.imu.gyroscope[0] = msg.angular_velocity.x;
    _lowState.imu.gyroscope[1] = msg.angular_velocity.y;
    _lowState.imu.gyroscope[2] = msg.angular_velocity.z;
    // std::cout << "msg.angular_velocity.x=" <<msg.angular_velocity.x << std::endl;
    
    _lowState.imu.acceleration[0] = msg.linear_acceleration.x;
    _lowState.imu.acceleration[1] = msg.linear_acceleration.y;
    _lowState.imu.acceleration[2] = msg.linear_acceleration.z;
}

void IOSDK::LegcontrolCallback(const bengine_legged_msgs::LowState& msg)
{
    for(int i=0; i<12; i++)
    {
         _lowState.motorState[i] = msg.motorState[i];
    }
}

#endif  // COMPILE_WITH_REAL_ROBOT