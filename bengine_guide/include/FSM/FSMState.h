#ifndef FSMSTATE_H
#define FSMSTATE_H

#include <string>
#include <iostream>
#include <unistd.h>
#include "control/CtrlComponents.h"
#include "message/LowlevelCmd.h"
#include "message/LowlevelState.h"
#include "common/enumClass.h"
#include "common/mathTools.h"
#include "common/mathTypes.h"
#include "common/timeMarker.h"
#include "interface/CmdPanel.h"

class FSMState{
public:
    FSMState(CtrlComponents *ctrlComp, FSMStateName stateName, std::string stateNameString);

    virtual void enter() = 0;               // 进入状态时执行一次
    virtual void run() = 0;                 // 状态运行（每个控制周期）
    virtual void exit() = 0;                // 退出状态时执行一次
    virtual FSMStateName checkChange() {return FSMStateName::INVALID;}

    FSMStateName _stateName;                // 状态名称枚举
    std::string _stateNameString;           // 状态名称字符串
protected:
    CtrlComponents *_ctrlComp;              // 控制组件指针
    FSMStateName _nextStateName;

    LowlevelCmd *_lowCmd;                   // 底层命令
    LowlevelState *_lowState;               // 底层状态
    UserValue _userValue;                   // 用户输入值
};

#endif  // FSMSTATE_H