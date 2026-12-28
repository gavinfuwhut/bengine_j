#include "FSM/Show_date.h"

SHOW::SHOW(CtrlComponents *ctrlComp, FSM* getFSMState)
            :_ctrlComp(ctrlComp),_getFSMState(getFSMState)
{
    _lowState = _ctrlComp->lowState;
    _FSMstate = _getFSMState->getFSW();
    initialize();
    show = true;
    _show = std::thread(&SHOW::showdata, this);

}

SHOW::~SHOW()
{
    show =false;
    _show.join();
}

void SHOW::showdata()
{
    while(show)
    {
        run();
            // 
             
//         // 短暂暂停以更新显示
        plt::pause(0.001);
    }
}

void SHOW::initialize(){

    _stateName = FSMStateName::INVALID;
    _nextStateName = FSMStateName::INVALID;
}

void SHOW::run()
{
    _stateName = checkChange();
    if(_stateName!=_nextStateName)
    {
        _ctrlComp->plot->DePlot();
        
        _AddPlot();
        
        _nextStateName = _stateName;
        i++;
    }
    add_show();

}

void SHOW::_AddPlot()
{
    switch (_stateName)
    {
    case FSMStateName::STEPTEST:
        _ctrlComp->plot->addPlot("RB", 3, {"Fx", "Fy", "Fz"});
        _ctrlComp->plot->addPlot("LB", 3, {"Fx", "Fy", "Fz"});
        break;
    case FSMStateName::SWINGTEST:
        // _ctrlComp->plot->addPlot("SW_RF", 3, {"sw_Fx", "sw_Fy", "sw_Fz"});
        // _ctrlComp->plot->addPlot("SW_RF_torque", 3, {"sita1", "sita2", "sita3"});
        _ctrlComp->plot->addPlot("SW_RF_gait", 2, {"Tx-z","Dx-z"});
        // _ctrlComp->plot->addPlot3D ("SW_RF_gait", 2, {"Tx-z","Dx-z"});
        break;
    default:
        break;
    }
}

void SHOW::add_show()
{
    switch (_stateName)
    {
    case FSMStateName::STEPTEST:
        _ctrlComp->plot->addFrame("RB", _FSMstate->stepTest->getforce().col(2));
        _ctrlComp->plot->addFrame("LB", _FSMstate->stepTest->getforce().col(3));       
        _ctrlComp->plot->showPlotAll();
        // _ctrlComp->plot->showPlot(std::vector<std::string>{"RB", "LB"});
        break;
    case FSMStateName::SWINGTEST:
        // _ctrlComp->plot->addFrame("SW_RF", _FSMstate->swingTest->RF_force); 
        // _ctrlComp->plot->addFrame("SW_RF_torque", _FSMstate->swingTest->RFtorque); 
        
        xs << _FSMstate->swingTest->RFfootpos(0), _FSMstate->swingTest->RFDfootpos(0);        // 曲线1 的 x = t1，曲线2 的 x = t2
        ys << _FSMstate->swingTest->RFfootpos(1), _FSMstate->swingTest->RFDfootpos(1);        // 曲线1 的 y = y1，曲线2 的 y = y2    
        zs << _FSMstate->swingTest->RFfootpos(2), _FSMstate->swingTest->RFDfootpos(2);        // 曲线1 的 y = y1，曲线2 的 y = y2  
        // _ctrlComp->plot->addFrame3D("SW_RF_gait", xs,ys, zs);  
        _ctrlComp->plot->addFrame("SW_RF_gait", xs,zs);

        // _ctrlComp->plot->showPlot("SW_RF"); 
        // _ctrlComp->plot->showPlot("SW_RF_torque"); 
        _ctrlComp->plot->showPlot("SW_RF_gait");
        // _ctrlComp->plot->showPlot3D("SW_RF_gait"); 
        break;
    
    default:
        break;
    }
}


FSMStateName SHOW::checkChange(){

    if(_lowState->userCmd == UserCommand::L2_A){
        return FSMStateName::FIXEDSTAND;
    }
    else if(_lowState->userCmd == UserCommand::L2_X){
        return FSMStateName::FREESTAND;
    }
    else if(_lowState->userCmd == UserCommand::START){
        return FSMStateName::TROTTING;
    }
    else if(_lowState->userCmd == UserCommand::L1_X){
        return FSMStateName::BALANCETEST;
    }
    else if(_lowState->userCmd == UserCommand::L1_A){
        return FSMStateName::SWINGTEST;
    }
    else if(_lowState->userCmd == UserCommand::L1_Y){
        
        return FSMStateName::STEPTEST;
    }
    else{
        return _nextStateName;
    }
}