#ifndef TROTTING_H
#define TROTTING_H

#include "FSM/FSMState.h"
#include "Gait/GaitGenerator.h"
#include "control/BalanceCtrl.h"

class State_Trotting : public FSMState{
public:
    State_Trotting(CtrlComponents *ctrlComp);
    ~State_Trotting();
    void enter();                                   // 进入：对齐初始位置/姿态、清零速度与手柄、重启步态
    void run();                                     // 每拍：状态读取、指令计算、步态、力矩、增益切换
    void exit();
    virtual FSMStateName checkChange();
//     void setHighCmd(double vx, double vy, double wz);
    void changePD();
private:
    void calcTau();                                 // 支撑腿 QP + 摆动腿 PD → 关节力矩
    void calcQQd();                                 // 逆运动学得到目标关节角/角速度（当前仅计算不发送）
    void calcCmd();                                 // 手柄 → 期望速度/位置/姿态 + 限幅
    virtual void getUserCmd();                      // 手柄 → 机体系期望速度/偏航角速度
    void calcBalanceKp();
    bool checkStepOrNot();                          // 是否满足起步/行走条件

    GaitGenerator *_gait;                           //生成足端轨迹
    Estimator *_est;                                //估计器
    QuadrupedRobot *_robModel;
    BalanceCtrl *_balCtrl;

    // ==== 机器人当前状态 ====
    Vec3  _posBody, _velBody;                       // 机身世界系位置/速度
    double _yaw, _dYaw;                             // 机身偏航角/角速度
    Vec34 _posFeetGlobal, _velFeetGlobal;           // 4 足世界系位置/速度
    Vec34 _posFeet2BGlobal;                         //足端在机身坐标系{b}下相对于机身中心的目标位置坐标
    RotMat _B2G_RotMat, _G2B_RotMat;                // 姿态旋转矩阵及转置
    Vec12 _q;                                       // 当前关节角

    // ==== 指令 ====
    Vec3 _pcd;                                      //机身在世界坐标系{s}下的目标位置，// 期望机身世界位置（积分所得）
    Vec3 _vCmdGlobal, _vCmdBody;                    //机身在世界坐标系{s}下的目标速度，机身在机身坐标系{b}下的目标速度，// 世界系/机体系期望速度
    double _yawCmd, _dYawCmd;                       // 期望偏航角/角速度/滤波上拍值
    double _dYawCmdPast;
    Vec3 _wCmdGlobal;                               //机身在世界坐标系{s}下的 目标 旋转角速度向量
    Vec34 _posFeetGlobalGoal, _velFeetGlobalGoal;   //足端在世界坐标系{s}下的目标位置，足端在世界坐标系{s}下的目标速度
    Vec34 _posFeet2BGoal, _velFeet2BGoal;           //足端在机身坐标系{b}下相对于机身中心的目标位置坐标,足端在机身坐标系{b}下相对于机身中心的目标速度
    RotMat _Rd;                                     //机身目标姿态的旋转矩阵
    Vec3 _ddPcd, _dWbd;                             //机身在世界坐标系{s}下的目标线加速度，机身在世界坐标系{s}下的目标角加速度
    Vec34 _forceFeetGlobal, _forceFeetBody;         //足端在世界坐标系{s}下的目标足端力，足端在机身坐标系{b}下的目标足端力
    Vec34 _qGoal, _qdGoal;                          //各个关节的目标角度,各个关节的目标角速度
    Vec12 _tau;                                     //各个关节的前馈力矩

    // Control Parameters
    double _gaitHeight;                             //摆动腿轨迹的抬腿高度
    Vec3 _posError, _velError;
    Mat3 _Kpp, _Kdp, _Kdw;                          // 位置 P 增益，用于机身平衡控制器
    double _kpw;
    Mat3 _KpSwing, _KdSwing;                        // 摆动腿 PD 增益
    Vec2 _vxLim, _vyLim, _wyawLim;                  // 机体系速度/偏航速度限幅
    Vec4 *_phase;
    VecInt4 *_contact;

//     // Calculate average value
//     AvgCov *_avg_posError = new AvgCov(3, "_posError", true, 1000, 1000, 1);
//     AvgCov *_avg_angError = new AvgCov(3, "_angError", true, 1000, 1000, 1000);
};

#endif  // TROTTING_H