#include "Gait/FeetEndCal.h"

FeetEndCal::FeetEndCal(CtrlComponents *ctrlComp)
           : _est(ctrlComp->estimator), _lowState(ctrlComp->lowState),
             _robModel(ctrlComp->robotModel){
    _Tstance  = ctrlComp->waveGen->getTstance();        // 站立相周期
    _Tswing   = ctrlComp->waveGen->getTswing();         // 摆动相周期

    // 速度误差修正系数，// Raibert 速度误差修正系数（当前为常值，量纲 1/(m/s)）
    _kx = 0.005;
    _ky = 0.005;
    _kyaw = 0.005;

    // 计算每条腿的半径和初始角度，// 由中性站姿反算每腿的半径与方位角
    Vec34 feetPosBody = _robModel->getFeetPosIdeal();
    for(int i(0); i<4; ++i){
        _feetRadius(i)    = sqrt( pow(feetPosBody(0, i), 2) + pow(feetPosBody(1, i), 2) );
        _feetInitAngle(i) = atan2(feetPosBody(1, i), feetPosBody(0, i));
    }
}

FeetEndCal::~FeetEndCal(){

}

Vec3 FeetEndCal::calFootPos(int legID, Vec2 vxyGoalGlobal, float dYawGoal, float phase){
    // ① 取当前机身速度和角速度（世界系）
    _bodyVelGlobal = _est->getVelocity();
    _bodyWGlobal = _lowState->getGyroGlobal();

    // ② 计算世界系下的足端前馈 + 修正偏移
    // 前馈: v*(1-phase)*Tswing  = 摆动剩余时间内的机身位移
    //       v*Tstance/2         = 支撑相中点补偿（让腿在支撑期间的平均位置对准机身）
    // 修正: k*(v - vGoal)       = Raibert 误差修正项
    _nextStep(0) = _bodyVelGlobal(0)*(1-phase)*_Tswing + _bodyVelGlobal(0)*_Tstance/2 + _kx*(_bodyVelGlobal(0) - vxyGoalGlobal(0));
    _nextStep(1) = _bodyVelGlobal(1)*(1-phase)*_Tswing + _bodyVelGlobal(1)*_Tstance/2 + _ky*(_bodyVelGlobal(1) - vxyGoalGlobal(1));
    _nextStep(2) = 0;

    // ③ 偏航前馈+修正
    _yaw = _lowState->getYaw();             // 当前世界系偏航角
    _dYaw = _lowState->getDYaw();           // 当前世界系偏航角速度
    _nextYaw = _dYaw*(1-phase)*_Tswing + _dYaw*_Tstance/2 + _kyaw*(dYawGoal - _dYaw);       // 摆动剩余时间内会转过的偏航，支撑中点补偿，偏航速度误差修正

    // ④ 把“绕机身旋转”叠加为 xy 偏移
    // 通过把中性站姿的腿端沿机身以 (yaw + initAngle + nextYaw) 投影到地面
    _nextStep(0) += _feetRadius(legID) * cos(_yaw + _feetInitAngle(legID) + _nextYaw);
    _nextStep(1) += _feetRadius(legID) * sin(_yaw + _feetInitAngle(legID) + _nextYaw);

    // ⑤ 足端世界坐标 = 机身世界位置 + 偏移；z 强制为 0（地面高度约定）
    _footPos = _est->getPosition() + _nextStep;
    _footPos(2) = 0.0;

    return _footPos;
}