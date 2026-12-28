#ifndef FEETENDCAL_H
#define FEETENDCAL_H

#include "control/CtrlComponents.h"
#include "message/LowlevelState.h"

class FeetEndCal{
public:
    FeetEndCal(CtrlComponents *ctrlComp);       // 构造：从组件包读取周期与中性站姿
    ~FeetEndCal();
    // 计算第 legID 条腿在摆动相 phase 时的落足点（世界坐标系，z=0）
    // vxyGoalGlobal: 期望机身水平速度（世界坐标系）
    // dYawGoal:      期望偏航角速度（rad/s）
    // phase:         当前该腿摆动相相位 ∈[0,1]
    Vec3 calFootPos(int legID, Vec2 vxyGoalGlobal, float dYawGoal, float phase);
private:
    LowlevelState *_lowState;
    Estimator *_est;
    QuadrupedRobot *_robModel;

    Vec3 _nextStep, _footPos;   // 中间量：下一落足偏移 & 最终足端位置
    Vec3 _bodyVelGlobal;        // linear velocity，// 机身当前世界系线速度
    Vec3 _bodyAccGlobal;        // linear accelerator，// 机身当前世界系线加速度（声明但当前未用）
    Vec3 _bodyWGlobal;          // angular velocity，// 机身当前世界系角速度

    Vec4 _feetRadius, _feetInitAngle;   //每条腿的半径和初始角度，// 4 腿中性半径/方位角
    float _yaw, _dYaw, _nextYaw;        // 当前/预测偏航

    float _Tstance, _Tswing;            // 站立/摆动时长
    float _kx, _ky, _kyaw;              // 速度误差修正增益（Raibert 增益）
};

#endif  // FEETENDCAL_H