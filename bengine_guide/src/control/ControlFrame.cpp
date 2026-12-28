#include "control/ControlFrame.h"

ControlFrame::ControlFrame(CtrlComponents *ctrlComp):_ctrlComp(ctrlComp){
    _FSMController = new FSM(_ctrlComp);
    _show= new SHOW(_ctrlComp,_FSMController);
}

void ControlFrame::run(){
    _FSMController->run();
}