#ifndef STATE_SWINGTEST_H
#define STATE_SWINGTEST_H

#include "FSM/FSMState.h"

class State_SwingTest : public FSMState{
public:
    State_SwingTest(CtrlComponents *ctrlComp);
    ~State_SwingTest();
    void enter();
    void run();
    void exit();
    FSMStateName checkChange();
    Vec3 RF_force;
    Vec3 RFtorque;
    Vec3 RFDfootpos;
    Vec3 RFfootpos;
private:
    void _positionCtrl();
    void _torqueCtrl();
    void _updateTrajectory();
    void changePD();

    Vec34 _initFeetPos, _feetPos;
    Vec3  _initPos, _posGoal;
    Vec12 _targetPos;
    Mat3 _Kp, _Kd;

    // ---- 轨迹参数 ----
    float _phase;          // 当前相位 [0, 2π)
    float _phaseRate;      // 相位速度 rad/s
    float _swingPeriod;    // 摆动周期 s
    float _stepLength;     // 前后摆幅 (m)
    float _swingHeight;    // 抬腿高度 (m)
    float _lateralAmp;     // 侧向摆幅 (m)
    bool  _useTorque;      // 是否额外叠加力矩前馈
};

#endif  // STATE_SWINGTEST_H