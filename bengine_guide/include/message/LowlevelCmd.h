#ifndef LOWLEVELCMD_H
#define LOWLEVELCMD_H

#include "common/mathTypes.h"
#include "common/mathTools.h"

struct MotorCmd{
    float position;
    float velocity;
    float torque;
    float Kp;
    float Kd;

    MotorCmd(){
        position = 0;
        velocity = 0;
        torque = 0;
        Kp = 0;
        Kd = 0;
    }
};

struct LowlevelCmd{
    MotorCmd motorCmd[12];


/*****************************************************************************************************/
/****************************      ***设置电机位置、速度、力矩***     ************************************/
/*****************************************************************************************************/
    
    //设置控制命令位置，
    void set_position(Vec12 q){
        for(int i(0); i<12; ++i){
            motorCmd[i].position = q(i);
        }
    }
    
    //设置控制命令位置，分为四条腿赋予
    void set_position(int legID, Vec3 qi){
        motorCmd[legID*3+0].position = qi(0);
        motorCmd[legID*3+1].position = qi(1);
        motorCmd[legID*3+2].position = qi(2);
    }
    
    //设置控制命令速度，
    void set_velocity(Vec12 qd){
        for(int i(0); i<12; ++i){
            motorCmd[i].velocity = qd(i);
        }
    }

    //设置控制命令速度，分为四条腿赋予
    void set_velocity(int legID, Vec3 qdi){
        motorCmd[legID*3+0].velocity = qdi(0);
        motorCmd[legID*3+1].velocity = qdi(1);
        motorCmd[legID*3+2].velocity = qdi(2);
    }

    //设置控制命令力矩，
    void set_torque(Vec12 tau, Vec2 torqueLimit = Vec2(-50, 50)){
        for(int i(0); i<12; ++i){
            if(std::isnan(tau(i))){
                printf("[ERROR] The setTau function meets Nan\n");
            }
            motorCmd[i].torque = saturation(tau(i), torqueLimit);
        }
    }
    
/*****************************************************************************************************/
/****************************      ***设置电机速度、力矩为零***     ************************************/
/*****************************************************************************************************/

    //设置控制命令速度为零,设置单条腿
    void setZero_velocity(int legID){
        motorCmd[legID*3+0].velocity = 0;
        motorCmd[legID*3+1].velocity = 0;
        motorCmd[legID*3+2].velocity = 0;
    }

    //设置控制命令速度为零,设置四条腿
    void setZero_velocity(){
        for(int i(0); i<4; ++i){
            setZero_velocity(i);
        }
    }
    
    //设置控制命令力矩为零,设置单条腿
    void setZero_torque(int legID){
        motorCmd[legID*3+0].torque = 0;
        motorCmd[legID*3+1].torque = 0;
        motorCmd[legID*3+2].torque = 0;
    }

/*****************************************************************************************************/
/****************************      ***设置电机刚度、阻尼***     ************************************/
/*****************************************************************************************************/

    //设置仿真机器人站立刚度和阻尼,设置单条腿
    void setSimStanceGain(int legID){

        motorCmd[legID*3+0].Kp = 110;
        motorCmd[legID*3+0].Kd = 35;

        motorCmd[legID*3+1].Kp = 120;
        motorCmd[legID*3+1].Kd = 40;

        motorCmd[legID*3+2].Kp = 130;
        motorCmd[legID*3+2].Kd = 45;
    }

    //设置真实机器人站立刚度和阻尼,设置单条腿
    void setRealStanceGain(int legID){

        motorCmd[legID*3+0].Kp = 100;
        motorCmd[legID*3+0].Kd = 35;

        motorCmd[legID*3+1].Kp = 120;
        motorCmd[legID*3+1].Kd = 40;

        motorCmd[legID*3+2].Kp = 130;
        motorCmd[legID*3+2].Kd = 45;
    }

    //设置刚度和阻尼为零,设置单条腿
    void setZeroGain(int legID){

        motorCmd[legID*3+0].Kp = 0;
        motorCmd[legID*3+0].Kd = 0;

        motorCmd[legID*3+1].Kp = 0;
        motorCmd[legID*3+1].Kd = 0;

        motorCmd[legID*3+2].Kp = 0;
        motorCmd[legID*3+2].Kd = 0;
    }

    //设置刚度和阻尼为零,设置四条腿
    void setZeroGain(){
        for(int i(0); i<4; ++i){
            setZeroGain(i);
        }
    }

    //设置支撑腿刚度和阻尼为零
    void setStableGain(int legID){

        motorCmd[legID*3+0].Kp = 0.8;
        motorCmd[legID*3+0].Kd = 0.8;

        motorCmd[legID*3+1].Kp = 0.8;
        motorCmd[legID*3+1].Kd = 0.8;

        motorCmd[legID*3+2].Kp = 0.8;
        motorCmd[legID*3+2].Kd = 0.8;
    }

    //设置四条支撑腿刚度和阻尼为零
    void setStableGain(){
        for(int i(0); i<4; ++i){
            setStableGain(i);
        }
    }

    //设置摆动腿刚度和阻尼为零
    void setSwingGain(int legID){

        motorCmd[legID*3+0].Kp = 30;
        motorCmd[legID*3+0].Kd = 12;

        motorCmd[legID*3+1].Kp = 15;
        motorCmd[legID*3+1].Kd = 5;

        motorCmd[legID*3+2].Kp = 10;
        motorCmd[legID*3+2].Kd = 3;
    }
};

#endif  //LOWLEVELCMD_H