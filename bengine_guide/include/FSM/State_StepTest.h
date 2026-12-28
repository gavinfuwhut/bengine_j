#ifndef STEPTEST_H
#define STEPTEST_H

#include "FSM/FSMState.h"

class State_StepTest : public FSMState{
public:
    State_StepTest(CtrlComponents *ctrlComp);
    ~State_StepTest();
    void enter();
    void run();
    void exit();
    FSMStateName checkChange();
    void changePD();
    Vec34 getforce(){return _posFeetGlobal;}
private:
    void calcTau();

    float _gaitHeight;                      // 抬腿高度

    Estimator *_est;
    QuadrupedRobot *_robModel;
    BalanceCtrl *_balCtrl;

    VecInt4 *_contact;                      // 触地标志（来自 WaveGenerator）
    Vec4 *_phase;                           // 相位（来自 WaveGenerator）

    RotMat _Rd;                             // 目标姿态
    Vec3 _pcd;                              // 目标位置
    Mat3 _Kpp, _Kpw, _Kdp, _Kdw;            // 机身 PD 增益（注意 _Kpw 是矩阵，非标量）
    Mat3 _KpSwing, _KdSwing;                // 摆动腿 PD 增益
    Vec3 _ddPcd, _dWbd;                     // 期望加速度

    Vec12 _q, _tau;                         // 当前关节角、关节力矩
    Vec3 _posBody, _velBody;
    RotMat _B2G_RotMat, _G2B_RotMat;
    Vec34 _posFeet2BGlobal;                 // 足端相对机身的全局朝向位置
    Vec34 _posFeetGlobalInit, _posFeetGlobalGoal, _velFeetGlobalGoal;       // 进入时足端世界系位置（参考），目标足端世界系位置，目标足端世界系速度
    Vec34 _posFeetGlobal, _velFeetGlobal;                                   // 估计当前世界系足端位置/速度
    Vec34 _forceFeetGlobal, _forceFeetBody;                                 // 足端期望力（世界 / 机身）
};

#endif  // STEPTEST_H