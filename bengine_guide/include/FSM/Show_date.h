#ifndef SHOW_DATE_H
#define SHOW_DATE_H

#include "FSM/FSM.h"

class SHOW{
public:
    SHOW(CtrlComponents *ctrlComp, FSM* getFSMState);
    ~SHOW();
    std::thread _show;
    void showdata();
    FSMStateName checkChange();
    void initialize(); 
    void run(); 
    void _AddPlot();
    void add_show();
    int i;
    Vec2 xs, ys, zs;
    // void GetData();
    
private:
    FSM* _getFSMState;
    CtrlComponents *_ctrlComp;
    LowlevelState *_lowState;  
    FSMStateList *_FSMstate;                // 所有状态实例 
    FSMStateName _stateName;
    FSMStateName _nextStateName;            // 下一个状态名称   

    bool show;
    bool show_add;
    // bool show_tau;
    
};

#endif 