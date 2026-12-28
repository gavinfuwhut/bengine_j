#ifndef LOWLEVELSTATE_HPP
#define LOWLEVELSTATE_HPP

#include <iostream>
#include "common/mathTypes.h"
#include "common/mathTools.h"
#include "interface/CmdPanel.h"
#include "common/enumClass.h"

struct MotorState
{
    float position;
    float velocity;
    float torque;
    float temperature;

    MotorState(){
        position = 0;
        velocity =0;
        torque =0;
        temperature =0;
    }
};

struct IMU
{
    float quaternion[4];    // w, x, y, z四元数
    float gyroscope[3];
    float accelerometer[3];

    IMU(){
        for(int i = 0; i < 3; i++){
            quaternion[i] = 0;
            gyroscope[i] = 0;
            accelerometer[i] = 0;
        }
        quaternion[3] = 0;
    }
    //实现四元数到旋转矩阵的转换
    RotMat getRotMat(){
        Quat quat;
        quat << quaternion[0], quaternion[1], quaternion[2], quaternion[3];
        return quatToRotMat(quat);
    }

    //获取加速度
    Vec3 getAcc(){
        Vec3 acc;
        acc << accelerometer[0], accelerometer[1], accelerometer[2];
        return acc;
    }

    //获取角速度
    Vec3 getGyro(){
        Vec3 gyro;
        gyro << gyroscope[0], gyroscope[1], gyroscope[2];
        return gyro;
    }

    //获取四元数
    Quat getQuat(){
        Quat q;
        q << quaternion[0], quaternion[1], quaternion[2], quaternion[3];
        return q;
    }
};

struct LowlevelState
{
    Vec12 Vmc_pd;
    IMU imu;
    MotorState motorState[12];
    UserCommand userCmd;
    UserValue userValue;

/*****************************************************************************************************/
/****************************      ***获取电机位置、速度***     ************************************/
/*****************************************************************************************************/

    //获取电机角度
    Vec34 get_position(){
        Vec34 qLegs;
        for(int i(0); i < 4; ++i){
            qLegs.col(i)(0) = motorState[3*i    ].position;
            qLegs.col(i)(1) = motorState[3*i + 1].position;
            qLegs.col(i)(2) = motorState[3*i + 2].position;
        }
        return qLegs;
    }

    //获取电机转速
    Vec34 get_velocity(){
        Vec34 qdLegs;
        for(int i(0); i < 4; ++i){
            qdLegs.col(i)(0) = motorState[3*i    ].velocity;
            qdLegs.col(i)(1) = motorState[3*i + 1].velocity;
            qdLegs.col(i)(2) = motorState[3*i + 2].velocity;
        }
        return qdLegs;
    }

/*****************************************************************************************************/
/****************************      ***获取IMU状态***     ************************************/
/*****************************************************************************************************/

    //获取IMU四元数旋转矩阵
    RotMat getRotMat(){
        return imu.getRotMat();
    }
    //获取IMU加速度
    Vec3 getAcc(){
        return imu.getAcc();
    }
    //获取陀螺仪角速度
    Vec3 getGyro(){
        return imu.getGyro();
    }
    //获取全局坐标系加速度
    Vec3 getAccGlobal(){
        return getRotMat() * getAcc();
    }
    //实现了将陀螺仪测量的角速度从局部坐标系转换到全局坐标系
    Vec3 getGyroGlobal(){
        return getRotMat() * getGyro();
    }
    //从IMU姿态中提取偏航角（绕Z轴的旋转）
    double getYaw(){
        return rotMatToRPY(getRotMat())(2);
    }
    //获取偏航角速度（Yaw角的变化率）
    double getDYaw(){
        return getGyroGlobal()(2);
    }

    void setQ(Vec12 q){
        for(int i(0); i<12; ++i){
            motorState[i].position = q(i);
        }
    }
};

#endif  //LOWLEVELSTATE_HPP