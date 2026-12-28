#include "FSM/State_StepTest.h"

State_StepTest::State_StepTest(CtrlComponents *ctrlComp)
                  :FSMState(ctrlComp, FSMStateName::STEPTEST, "stepTest"),
                  _est(ctrlComp->estimator), _robModel(ctrlComp->robotModel), 
                  _balCtrl(ctrlComp->balCtrl), _contact(ctrlComp->contact),
                  _phase(ctrlComp->phase){

    _gaitHeight = 0.05;                     // 抬腿 5cm（比 Trotting 的 8cm 保守）


    // 摆动腿跟踪增益：横向较硬(600)、纵向 z 稍软(200)
    _KpSwing = Vec3(600, 600, 200).asDiagonal();
    _KdSwing = Vec3(20, 20, 5).asDiagonal();            // z 阻尼也较小（因为 z 轨迹本身带精确前馈）

    // 机身 PD：x/y 很软(50/5)，z 很硬(300/20)，姿态三轴一致(600/10)
    _Kpp = Vec3(50, 50, 300).asDiagonal();
    _Kpw = Vec3(600, 600, 600).asDiagonal();
    _Kdp = Vec3(5, 5, 20).asDiagonal();
    _Kdw = Vec3(10, 10, 10).asDiagonal();
}

State_StepTest::~State_StepTest()
{
    
}


void State_StepTest::changePD(){
    int Kpp,Kdp,Kpw,Kdw,Kps,Kds;
    Kpp=80+_lowState->Vmc_pd[0];    Kdp=15+_lowState->Vmc_pd[1];
    Kpw=350+_lowState->Vmc_pd[2];    Kdw=35+_lowState->Vmc_pd[3];
    Kps=50+_lowState->Vmc_pd[4];    Kds=10+_lowState->Vmc_pd[5];
    _Kpp = Vec3(Kpp, Kpp, Kpp).asDiagonal();               // 位置 P 增益，用于机身平衡控制器
    _Kdp = Vec3(Kdp, Kdp, Kdp).asDiagonal();               //位置阻尼
    _Kpw = Vec3(Kpw, Kpw, Kpw).asDiagonal();                                       // 姿态 P 增益
    _Kdw = Vec3(Kdw, Kdw, Kdw).asDiagonal();               //姿态阻尼
    _KpSwing = Vec3(Kps, Kps*2, Kps).asDiagonal();        // 摆动腿 P 增益
    _KdSwing = Vec3(Kds, Kds*2, Kds).asDiagonal();
}

void State_StepTest::enter(){
    _pcd = _est->getPosition();                     // 目标位置 = 当前位置
    _Rd  = _lowState->getRotMat();                  // 目标姿态 = 当前姿态
    _posFeetGlobalInit = _est->getFeetPos();        // 记录足端初始位置
    _posFeetGlobalGoal = _posFeetGlobalInit;        // 目标位置初始化为同一位置
    _ctrlComp->setStartWave();                      // 一进入就启动步态（WAVE_ALL）
    _ctrlComp->ioInter->zeroCmdPanel();
}

void State_StepTest::run(){
    changePD();
    _posBody = _est->getPosition();
    _velBody = _est->getVelocity();

    _B2G_RotMat = _lowState->getRotMat();
    _G2B_RotMat = _B2G_RotMat.transpose();

    // 对摆动腿生成 z 方向的目标位置/速度（仅 z 有变化，xy 保持 init）
    for(int i(0); i<4; ++i){
        if((*_contact)(i) == 0){
            // 位置：余弦抬腿 (0 → 2h → 0 型)
            _posFeetGlobalGoal(2, i) = _posFeetGlobalInit(2, i) + (1-cos((*_phase)(i)*2*M_PI))*_gaitHeight;
            // 速度：对 phase 求导 / dt
            //   z(φ) = init + h(1 - cos(2πφ))
            //   dz/dt = h · 2π · sin(2πφ) / Tswing
            // 注意这里没有除 Tswing！
            _velFeetGlobalGoal(2, i) = sin((*_phase)(i)*2*M_PI)*2*M_PI*_gaitHeight;
        }
    }

    calcTau();

    _lowCmd->setZeroGain();         // 关节增益清零 → 纯力矩模式
    _lowCmd->set_torque(_tau);      // 下发关节力矩
}

void State_StepTest::exit(){
    _ctrlComp->ioInter->zeroCmdPanel();
    _ctrlComp->setAllSwing();
}

FSMStateName State_StepTest::checkChange(){
    if(_lowState->userCmd == UserCommand::L2_B){
        return FSMStateName::PASSIVE;
    }
    else if(_lowState->userCmd == UserCommand::L2_A){
        return FSMStateName::FIXEDSTAND;
    }
    else{
        return FSMStateName::STEPTEST;
    }
}

void State_StepTest::calcTau(){
    // 机身加速度需求
    _ddPcd = _Kpp*(_pcd - _posBody) + _Kdp * (Vec3(0, 0, 0) - _velBody);
    _dWbd  = _Kpw*rotMatToExp(_Rd*_G2B_RotMat) + _Kdw * (Vec3(0, 0, 0) - _lowState->getGyroGlobal());

    _posFeet2BGlobal = _est->getPosFeet2BGlobal();
    _forceFeetGlobal = - _balCtrl->calF(_ddPcd, _dWbd, _B2G_RotMat, _posFeet2BGlobal, *_contact);
    
    _posFeetGlobal = _est->getFeetPos();
    _velFeetGlobal = _est->getFeetVel();
    for(int i(0); i<4; ++i){
        if((*_contact)(i) == 0){
            // 摆动腿用 PD 覆盖 BalanceCtrl 结果
            _forceFeetGlobal.col(i) = _KpSwing*(_posFeetGlobalGoal.col(i) - _posFeetGlobal.col(i)) + _KdSwing*(_velFeetGlobalGoal.col(i)-_velFeetGlobal.col(i));
        }
    }
    
    _forceFeetBody = _G2B_RotMat * _forceFeetGlobal;

    _q = vec34ToVec12(_lowState->get_position());
    _tau = _robModel->getTau(_q, _forceFeetBody);
}