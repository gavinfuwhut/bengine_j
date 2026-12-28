#include "common/bengineRobot.h"
#include <iostream>

/*****************************************************************************************************/
/****************************      ***Forward Kinematics正向运动学***     ************************************/
/*****************************************************************************************************/

//右前腿足端在 BODY 系下的位置
Vec3 QuadrupedRobot::getX(LowlevelState &state){
    return getFootPosition(state, 0, FrameType::BODY);
}

//以右前腿足端为参考，其他三足相对它的位置
Vec34 QuadrupedRobot::getVecXP(LowlevelState &state){
    Vec3 x = getX(state);
    Vec34 vecXP, qLegs;
    qLegs = state.get_position();           // 12 维当前关节角

    for(int i(0); i < 4; ++i){
        vecXP.col(i) = _Legs[i]->calcPEe2B(qLegs.col(i)) - x;   // 每条腿: 机体系足端位置 - 右前腿足端位置
    }
    return vecXP;
}

// Forward Kinematics(计算足端位置，正向运动学)
Vec3 QuadrupedRobot::getFootPosition(LowlevelState &state, int id, FrameType frame){
    Vec34 qLegs= state.get_position();

    if(frame == FrameType::BODY){
        return _Legs[id]->calcPEe2B(qLegs.col(id));
    }else if(frame == FrameType::HIP){
        return _Legs[id]->calcPEe2H(qLegs.col(id));
    }else{
        std::cout << "[ERROR] The frame of function: getFootPosition can only be BODY or HIP." << std::endl;
        exit(-1);
    }
}

// Forward derivative Kinematics计算足端速度
Vec3 QuadrupedRobot::getFootVelocity(LowlevelState &state, int id){
    Vec34 qLegs = state.get_position();
    Vec34 qdLegs= state.get_velocity();
    return _Legs[id]->calcVEe(qLegs.col(id), qdLegs.col(id));
}

// Forward Kinematics获取四条腿足端位置加入世界坐标系
Vec34 QuadrupedRobot::getFeet2BPositions(LowlevelState &state, FrameType frame){
    Vec34 feetPos;
    if(frame == FrameType::GLOBAL){
        for(int i(0); i<4; ++i){
            feetPos.col(i) = getFootPosition(state, i, FrameType::BODY);
        }
        feetPos = state.getRotMat() * feetPos;      // R_sb * p_b，仅旋转，不含平移
    }
    else if((frame == FrameType::BODY) || (frame == FrameType::HIP)){
        for(int i(0); i<4; ++i){
            feetPos.col(i) = getFootPosition(state, i, frame);
        }
    }
    else{
        std::cout << "[ERROR] Frame error of function getFeet2BPositions" << std::endl;
        exit(-1);
    }
    return feetPos;
}

// Forward Kinematics获取四条腿足端速度加入世界坐标系
Vec34 QuadrupedRobot::getFeet2BVelocities(LowlevelState &state, FrameType frame){
    Vec34 feetVel;
    for(int i(0); i<4; ++i){
        feetVel.col(i) = getFootVelocity(state, i);         // 各腿关节贡献速度（BODY朝向，相对髋）
    }

    if(frame == FrameType::GLOBAL){
        Vec34 feetPos = getFeet2BPositions(state, FrameType::BODY);
        feetVel += skew(state.getGyro()) * feetPos;         // + ω × r 项
        return state.getRotMat() * feetVel;                 // 转到世界朝向,
    }
    else if((frame == FrameType::BODY) || (frame == FrameType::HIP)){
        return feetVel;
    }
    else{
        std::cout << "[ERROR] Frame error of function getFeet2BVelocities" << std::endl;
        exit(-1);
    }   
}

Mat3 QuadrupedRobot::getJaco(LowlevelState &state, int legID){
    return _Legs[legID]->calcJaco(state.get_position().col(legID));
}


/*****************************************************************************************************/
/*************      ***逆向运动学批量接口：getQ（12 个关节角）、getQd（12 个关节角速度）。***     *****************/
/*****************************************************************************************************/

// Inverse Kinematics获取四条腿的关节角度
Vec12 QuadrupedRobot::getQ(const Vec34 &vecP, FrameType frame){
    Vec12 q;
    for(int i(0); i < 4; ++i){
        q.segment(3*i, 3) = _Legs[i]->calcQ(vecP.col(i), frame);
    }
    return q;
}

//获取12个电机的角速度
Vec12 QuadrupedRobot::getQd(const Vec34 &pos, const Vec34 &vel, FrameType frame){
    Vec12 qd;
    for(int i(0); i < 4; ++i){
        qd.segment(3*i, 3) = _Legs[i]->calcQd(pos.col(i), vel.col(i), frame);
    }
    return qd;
}


/*****************************************************************************************************/
/*************      ***静力学（VMC）：getTau（足端力 → 12 个关节力矩）***     *****************/
/*****************************************************************************************************/

//机器人静力学计算（类似VMC）
Vec12 QuadrupedRobot::getTau(const Vec12 &q, const Vec34 feetForce){
    Vec12 tau;
    for(int i(0); i < 4; ++i){
        tau.segment(3*i, 3) = _Legs[i]->calcTau(q.segment(3*i, 3), feetForce.col(i));
    }
    return tau;
}

BengineRobot::BengineRobot(){
    _Legs[0] = new BengineLeg(0, Vec3( 0.3526, -0.077, 0));             //右前腿
    _Legs[1] = new BengineLeg(1, Vec3( 0.3526,  0.077, 0));             //左前腿
    _Legs[2] = new BengineLeg(2, Vec3(-0.3526, -0.077, 0));             //右后腿
    _Legs[3] = new BengineLeg(3, Vec3(-0.3526,  0.077, 0));             //左后腿

    _feetPosNormalStand <<  0.3526,  0.3526, -0.3526, -0.3526,          //代表各个足端的中性落脚点在机身坐标系下的坐标
                           -0.200,  0.200, -0.200,  0.200,
                           -0.4500, -0.4500, -0.4500, -0.4500;

    _robVelLimitX << -0.4, 0.4;                                         //机器人在机身坐标系下x轴方向的平移速度区间
    _robVelLimitY << -0.3, 0.3;                                         //机器人在机身坐标系下y轴方向的平移速度区间
    _robVelLimitYaw << -0.5, 0.5;                                       //机器人在机身坐标系下绕z轴方向的转动角速度区间


// #ifdef COMPILE_WITH_REAL_ROBOT
//     _mass = 10.5;
//     _pcb << 0.04, 0.0, 0.0;
//     _Ib = Vec3(0.0792, 0.2085, 0.2265).asDiagonal();
// #endif  // COMPILE_WITH_REAL_ROBOT

// #ifdef COMPILE_WITH_SIMULATION
    _mass = 30;                                                         //机器人简化模型质量
    _pcb << -0.002, 0.0, 0.0;                                           // 质心相对机身系偏移
    _Ib = Vec3(0.065, 0.128, 0.102).asDiagonal();                       //机器人简化模型在机身坐标系下的转动惯量
// #endif  // COMPILE_WITH_SIMULATION
}