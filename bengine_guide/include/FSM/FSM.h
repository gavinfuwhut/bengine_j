#ifndef FSM_H
#define FSM_H

// FSM States
#include "FSM/FSMState.h"
#include "FSM/State_FixedStand.h"
#include "FSM/State_Passive.h"
#include "FSM/State_FreeStand.h"
// #include "FSM/State_Vmc.h"
#include "FSM/State_Trotting.h"
#include "FSM/State_BalanceTest.h"
#include "FSM/State_SwingTest.h"
#include "FSM/State_StepTest.h"
#include "common/enumClass.h"
#include "control/CtrlComponents.h"
#ifdef COMPILE_WITH_MOVE_BASE
    #include "FSM/State_move_base.h"
#endif  // COMPILE_WITH_MOVE_BASE

struct FSMStateList{
    FSMState *invalid;
    State_Passive *passive;                 // 阻尼状态（躺倒）
    State_FixedStand *fixedStand;           // 固定站立
    State_FreeStand *freeStand;             // 自由站立
    // // // State_Vmc *vmc;
    State_Trotting *trotting;            // 对角小跑
    State_BalanceTest *balanceTest;         // 平衡测试
    State_SwingTest *swingTest;             // 摆腿测试
    State_StepTest *stepTest;            // 跨步测试
#ifdef COMPILE_WITH_MOVE_BASE
    State_move_base *moveBase;
#endif  // COMPILE_WITH_MOVE_BASE

    void deletePtr(){
        delete invalid;
        delete passive;
        delete fixedStand;
        delete freeStand;
        // // delete vmc;
        delete trotting;
        delete balanceTest;
        delete swingTest;
        delete stepTest;
#ifdef COMPILE_WITH_MOVE_BASE
        delete moveBase;
#endif  // COMPILE_WITH_MOVE_BASE
    }
};

class FSM{
public:
    FSM(CtrlComponents *ctrlComp);
    ~FSM();
    void initialize();                      // 初始化状态机
    void run();                             // 执行状态机（每个控制周期调用）
    FSMStateList* getFSW(){return &_stateList;}
private:
    FSMState* getNextState(FSMStateName stateName);
    bool checkSafty();                      // 安全检查（机身倾角 > 60° 时切换到被动状态）
    CtrlComponents *_ctrlComp;
    FSMState *_currentState;                // 当前状态
    FSMState *_nextState;                   // 目标状态
    FSMStateName _nextStateName;            // 下一个状态名称
    FSMStateList _stateList;                // 所有状态实例
    FSMMode _mode;                          // 状态机模式 (NORMAL/CHANGE)
    long long _startTime;
    int count;
};


#endif  // FSM_H