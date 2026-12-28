#ifndef BENGINEROBOT_H
#define BENGINEROBOT_H

#include "common/bengineLeg.h"
#include "message/LowlevelState.h"

class QuadrupedRobot{
public:
    QuadrupedRobot(){};
    ~QuadrupedRobot(){}

    // Forward Kinematics正向运动学
    Vec3 getX(LowlevelState &state);                                                            // 右前腿足端在 BODY 系下的位置
    Vec34 getVecXP(LowlevelState &state);                                                       // 以右前腿足端为参考，其他三足相对它的位置
    Vec3 getFootPosition(LowlevelState &state, int id, FrameType frame);                        // 单足足端位置
    Vec3 getFootVelocity(LowlevelState &state, int id);                                         // 足端速度
    Vec34 getFeet2BPositions(LowlevelState &state, FrameType frame);                            // 4足位置（BODY/HIP/GLOBAL）
    Vec34 getFeet2BVelocities(LowlevelState &state, FrameType frame);                           // 4足速度（BODY/HIP/GLOBAL）
    Mat3 getJaco(LowlevelState &state, int legID);                                              // 单腿雅可比

    // Inverse Kinematics(Body/Hip Frame)逆向运动学批量接口：getQ（12 个关节角）、getQd（12 个关节角速度）。
    Vec12 getQ(const Vec34 &feetPosition, FrameType frame);                                     //计算电机角度，4足位置 -> 12关节角
    Vec12 getQd(const Vec34 &feetPosition, const Vec34 &feetVelocity, FrameType frame);         //获取12个电机的角速度，4足位置+速度 -> 12关节角速度

    //静力学（VMC）：getTau（足端力 → 12 个关节力矩）。
    Vec12 getTau(const Vec12 &q, const Vec34 feetForce);                                        //12关节角+4足力 -> 12关节力矩（VMC）


    Vec2 getRobVelLimitX(){return _robVelLimitX;}
    Vec2 getRobVelLimitY(){return _robVelLimitY;}
    Vec2 getRobVelLimitYaw(){return _robVelLimitYaw;}
    Vec34 getFeetPosIdeal(){return _feetPosNormalStand;}
    double getRobMass(){return _mass;}
    Vec3 getPcb(){return _pcb;}
    Mat3 getRobInertial(){return _Ib;}

protected:
    QuadrupedLeg* _Legs[4];
    Vec2 _robVelLimitX;                     // X 速度限幅
    Vec2 _robVelLimitY;                     // Y 速度限幅
    Vec2 _robVelLimitYaw;                   // Yaw 角速度限幅
    Vec34 _feetPosNormalStand;              //足端中性落脚点在机身坐标系下的坐标，中性站姿（3x4）
    double _mass;                           // 整机质量
    Vec3 _pcb;                              // 质心相对机身系偏移
    Mat3 _Ib;                               // 机体系转动惯量
};


class BengineRobot : public QuadrupedRobot{
public:
    BengineRobot();
    ~BengineRobot(){};
};

#endif  // BENGINEROBOT_H