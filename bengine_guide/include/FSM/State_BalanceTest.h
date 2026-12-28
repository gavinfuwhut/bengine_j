#ifndef BALANCETEST_H
#define BALANCETEST_H

#include "FSM/FSMState.h"

class State_BalanceTest : public FSMState{
public:
    State_BalanceTest(CtrlComponents *ctrlComp);
    ~State_BalanceTest(){}
    void enter();                   // 进入状态：初始化目标位姿、全足支撑、清空手柄指令
    void run();                     // 每周期：手柄→目标→PD→力矩→下发
    void exit();
    FSMStateName checkChange();
    void changePD();
private:
    void calcTau();

    Estimator *_est;                // 状态估计器
    QuadrupedRobot *_robModel;      // 运动学/静力学模型
    BalanceCtrl *_balCtrl;          // QP 力分配器
    VecInt4 *_contact;              // 触地标志

    // 期望 / 参考
    RotMat _Rd, _RdInit;            // 目标姿态 & 进入时初始姿态
    Vec3 _pcd, _pcdInit;            // 目标位置 & 进入时初始位置
    double _kpw;                    // 姿态角比例增益
    Mat3 _Kpp, _Kdp, _Kdw;          // 位置/速度/角速度增益矩阵
    Vec3 _ddPcd, _dWbd;             //期望机身线加速度与角加速度

    // 中间量
    Vec12 _q, _tau;                 // 当前关节角、关节力矩
    Vec3 _posBody, _velBody;                    // 当前机身位置/速度
    RotMat _B2G_RotMat, _G2B_RotMat;            // 机身↔世界旋转
    Vec34 _posFeet2BGlobal;                     // 4 足相对机身的世界朝向位置
    Vec34 _forceFeetGlobal, _forceFeetBody;     // 足端期望力

    // 手柄映射区间
    float _xMax, _xMin;
    float _yMax, _yMin;
    float _zMax, _zMin;
    float _yawMax, _yawMin;
};

#endif  // BALANCETEST_H