#include "FSM/State_Trotting.h"
#include <iomanip>

State_Trotting::State_Trotting(CtrlComponents *ctrlComp)
             :FSMState(ctrlComp, FSMStateName::TROTTING, "trotting"), 
              _est(ctrlComp->estimator), _phase(ctrlComp->phase), 
              _contact(ctrlComp->contact), _robModel(ctrlComp->robotModel), 
              _balCtrl(ctrlComp->balCtrl){
    _gait = new GaitGenerator(ctrlComp);

    _gaitHeight = 0.06;                                 //摆动腿轨迹的抬腿高度，// 摆动抬腿 8 cm

// #ifdef ROBOT_TYPE_Go1
    _Kpp = Vec3(70, 70, 70).asDiagonal();               // 位置 P 增益，用于机身平衡控制器
    _Kdp = Vec3(10, 10, 10).asDiagonal();               //位置阻尼
    _kpw = 780;                                         // 姿态 P 增益
    _Kdw = Vec3(70, 70, 70).asDiagonal();               //姿态阻尼
    _KpSwing = Vec3(400, 400, 400).asDiagonal();        // 摆动腿 P 增益
    _KdSwing = Vec3(10, 10, 10).asDiagonal();
// #endif

// // #ifdef ROBOT_TYPE_A1
// //     _Kpp = Vec3(20, 20, 100).asDiagonal();
// //     _Kdp = Vec3(20, 20, 20).asDiagonal();
// //     _kpw = 400;
// //     _Kdw = Vec3(50, 50, 50).asDiagonal();
// //     _KpSwing = Vec3(400, 400, 400).asDiagonal();
// //     _KdSwing = Vec3(10, 10, 10).asDiagonal();
// // #endif

    _vxLim = _robModel->getRobVelLimitX();              //机身坐标系{b}下 x 轴的移动速度区间
    _vyLim = _robModel->getRobVelLimitY();              //机身坐标系{b}下 y 轴的移动速度区间
    _wyawLim = _robModel->getRobVelLimitYaw();          //机身坐标系{b}下绕 z 轴转动角速度的区间

}

void State_Trotting::changePD(){
    int Kpp,Kdp,Kpw,Kdw,Kps,Kds;
    Kpp=80+_lowState->Vmc_pd[0];    Kdp=15+_lowState->Vmc_pd[1];
    Kpw=350+_lowState->Vmc_pd[2];    Kdw=35+_lowState->Vmc_pd[3];
    Kps=50+_lowState->Vmc_pd[4];    Kds=10+_lowState->Vmc_pd[5];
    _Kpp = Vec3(Kpp, Kpp, Kpp).asDiagonal();               // 位置 P 增益，用于机身平衡控制器
    _Kdp = Vec3(Kdp, Kdp, Kdp).asDiagonal();               //位置阻尼
    _kpw = Kpw;                                         // 姿态 P 增益
    _Kdw = Vec3(Kdw, Kdw, Kdw).asDiagonal();               //姿态阻尼
    _KpSwing = Vec3(Kps, Kps, Kps).asDiagonal();        // 摆动腿 P 增益
    _KdSwing = Vec3(Kds, Kds, Kds).asDiagonal();
}

State_Trotting::~State_Trotting(){
    delete _gait;
}

void State_Trotting::enter(){
    _pcd = _est->getPosition();                         //机身在世界坐标系{s}下的 目标 位置
    _pcd(2) = -_robModel->getFeetPosIdeal()(2, 0);      // 高度取中性站姿的负值（0.45）
    _vCmdBody.setZero();                                //机身在机身坐标系{b}下的 目标 速度
    _yawCmd = _lowState->getYaw();                      //机身在世界坐标系{s}下的 目标 偏航角
    _Rd = rotz(_yawCmd);                                //机身目标姿态的旋转矩阵
    _wCmdGlobal.setZero();                              //机身在世界坐标系{s}下的 目标 旋转角速度向量

    _ctrlComp->ioInter->zeroCmdPanel();
    _gait->restart();
}

void State_Trotting::exit(){
    _ctrlComp->ioInter->zeroCmdPanel();
    _ctrlComp->setAllSwing();
}

FSMStateName State_Trotting::checkChange(){
    if(_lowState->userCmd == UserCommand::L2_B){
        return FSMStateName::PASSIVE;
    }
    else if(_lowState->userCmd == UserCommand::L2_A){
        return FSMStateName::FIXEDSTAND;
    }
    else{
        return FSMStateName::TROTTING;
    }
}

void State_Trotting::run(){
    changePD();
     // ① 读当前机身/足端状态
    _posBody = _est->getPosition();                     //机身在世界坐标系{s}下的位置
    _velBody = _est->getVelocity();                     //机身在世界坐标系{s}下的速度
    _posFeet2BGlobal = _est->getPosFeet2BGlobal();      //足端在机身坐标系{b}下相对于机身中心的 目标 位置坐标
    _posFeetGlobal = _est->getFeetPos();                //足端在世界坐标系{s}下的位置坐标
    std::cout << "值 " << _posFeetGlobal << std::endl;
    _velFeetGlobal = _est->getFeetVel();                //足端在世界坐标系{s}下的速度
    _B2G_RotMat = _lowState->getRotMat();               //描述机身姿态的旋转矩阵 Rsb
    _G2B_RotMat = _B2G_RotMat.transpose();              //_B2G_RotMat 的转置矩阵
    _yaw = _lowState->getYaw();                         //机身在世界坐标系{s}下的偏航角 yaw
    _dYaw = _lowState->getDYaw();                       //机身在世界坐标系{s}下的偏航角速度，即绕 z 轴转动的角速度

    // ② 手柄 → 指令（机体系速度 + 期望偏航角速度）
    _userValue = _lowState->userValue;
    getUserCmd();                                       //获取键盘输入
    calcCmd();                                          // 转世界系 + 积分 + 限幅 + 目标姿态

    // ③ 步态
    _gait->setGait(_vCmdGlobal.segment(0,2), _wCmdGlobal(2), _gaitHeight);
    _gait->run(_posFeetGlobalGoal, _velFeetGlobalGoal);

    // ④ 力矩：支撑腿 QP + 摆动腿 PD
    calcTau();
    calcQQd();                                          // 逆运动学（当前仅调试）

    // ⑤ 是否起步 / 保持站立：根据指令与误差切换 WaveGenerator 的状态
    if(checkStepOrNot()){
        _ctrlComp->setStartWave();                      // 切到 WAVE_ALL
    }else{
        _ctrlComp->setAllStance();                      // 切到 STANCE_ALL
    }

    // ⑥ 下发
    _lowCmd->set_torque(_tau);   
    // _lowCmd->set_position(_q);                       
    _lowCmd->set_position(vec34ToVec12(_qGoal));
    // _lowCmd->set_velocity(vec34ToVec12(_qdGoal));

    // ⑦ 按 contact 给每条腿分配增益（摆动腿用 swing 增益，支撑腿用 stable 增益）
    for(int i(0); i<4; ++i){
        if((*_contact)(i) == 0){
            _lowCmd->setSwingGain(i);
        }else{
            _lowCmd->setStableGain(i);
        }
    }

}

bool State_Trotting::checkStepOrNot(){
    if( (fabs(_vCmdBody(0)) > 0.03) ||              // 前后速度指令 > 3cm/s
        (fabs(_vCmdBody(1)) > 0.03) ||              // 左右速度指令 > 3cm/s
        (fabs(_posError(0)) > 0.08) ||              // 位置误差 x > 8cm
        (fabs(_posError(1)) > 0.08) ||              // 位置误差 y > 8cm
        (fabs(_velError(0)) > 0.05) ||              // 速度误差 x > 5cm/s
        (fabs(_velError(1)) > 0.05) ||              // 速度误差 y > 5cm/s
        (fabs(_dYawCmd) > 0.20) ){                  // 期望偏航角速度 > 0.2 rad/s
        return true;
    }else{
        return false;
    }
}

// void State_Trotting::setHighCmd(double vx, double vy, double wz){
//     _vCmdBody(0) = vx;
//     _vCmdBody(1) = vy;
//     _vCmdBody(2) = 0; 
//     _dYawCmd = wz;
// }

void State_Trotting::getUserCmd(){
    /* Movement */
    _vCmdBody(0) =  invNormalize(_userValue.ly, _vxLim(0), _vxLim(1));      // 前后
    _vCmdBody(1) = -invNormalize(_userValue.lx, _vyLim(0), _vyLim(1));      // 左右（反向）
    _vCmdBody(2) = 0;

    /* Turning */
    _dYawCmd = -invNormalize(_userValue.rx, _wyawLim(0), _wyawLim(1));      // 摇杆右 → 右转(负)
    _dYawCmd = 0.9*_dYawCmdPast + (1-0.9) * _dYawCmd;                       // 一阶平滑：9 成旧值 + 1 成新值（截止约 10Hz）
    _dYawCmdPast = _dYawCmd;
}

void State_Trotting::calcCmd(){
    /* Movement */
    _vCmdGlobal = _B2G_RotMat * _vCmdBody;      // 机体系 → 世界系

    // 速度变化率限幅：与当前速度差不超过 ±0.2 m/s（软限，防止指令突变）
    _vCmdGlobal(0) = saturation(_vCmdGlobal(0), Vec2(_velBody(0)-0.2, _velBody(0)+0.2));
    _vCmdGlobal(1) = saturation(_vCmdGlobal(1), Vec2(_velBody(1)-0.2, _velBody(1)+0.2));

    // 位置指令积分：每次最多前进 v·dt，并且与当前实际位置差不超过 ±5cm
    _pcd(0) = saturation(_pcd(0) + _vCmdGlobal(0) * _ctrlComp->dt, Vec2(_posBody(0) - 0.05, _posBody(0) + 0.05));
    _pcd(1) = saturation(_pcd(1) + _vCmdGlobal(1) * _ctrlComp->dt, Vec2(_posBody(1) - 0.05, _posBody(1) + 0.05));

    _vCmdGlobal(2) = 0;

    /* Turning */
    _yawCmd = _yawCmd + _dYawCmd * _ctrlComp->dt;   // 偏航角积分
    _Rd = rotz(_yawCmd);                            // 目标姿态只含偏航（roll/pitch = 0）
    _wCmdGlobal(2) = _dYawCmd;                      // z 轴期望角速度 = 手柄偏航角速度
}

void State_Trotting::calcTau(){
    _posError = _pcd - _posBody;
    _velError = _vCmdGlobal - _velBody;

    // 机身加速度需求
    _ddPcd = _Kpp * _posError + _Kdp * _velError;                                                       //机身在世界坐标系{s}下的目标线加速度
    _dWbd  = _kpw*rotMatToExp(_Rd*_G2B_RotMat) + _Kdw * (_wCmdGlobal - _lowState->getGyroGlobal());     //机身在世界坐标系{s}下的目标角加速度

    // 加速度限幅（防过冲/过载）
    _ddPcd(0) = saturation(_ddPcd(0), Vec2(-3, 3));
    _ddPcd(1) = saturation(_ddPcd(1), Vec2(-3, 3));
    _ddPcd(2) = saturation(_ddPcd(2), Vec2(-5, 5));

    _dWbd(0) = saturation(_dWbd(0), Vec2(-40, 40));
    _dWbd(1) = saturation(_dWbd(1), Vec2(-40, 40));
    _dWbd(2) = saturation(_dWbd(2), Vec2(-10, 10));

    // 支撑腿：QP 力分配
    _forceFeetGlobal = - _balCtrl->calF(_ddPcd, _dWbd, _B2G_RotMat, _posFeet2BGlobal, *_contact);       //足端在世界坐标系{s}下的目标足端力

    // 摆动腿：独立 PD 跟踪摆线轨迹
    for(int i(0); i<4; ++i){
        if((*_contact)(i) == 0){
            _forceFeetGlobal.col(i) = _KpSwing*(_posFeetGlobalGoal.col(i) - _posFeetGlobal.col(i)) + _KdSwing*(_velFeetGlobalGoal.col(i)-_velFeetGlobal.col(i));
        }
    }

    _forceFeetBody = _G2B_RotMat * _forceFeetGlobal;                                                    //足端在机身坐标系{b}下的目标足端力
    _q = vec34ToVec12(_lowState->get_position());
    _tau = _robModel->getTau(_q, _forceFeetBody);                                                       //各个关节的前馈力矩
}

void State_Trotting::calcQQd(){

    Vec34 _posFeet2B;
    _posFeet2B = _robModel->getFeet2BPositions(*_lowState,FrameType::BODY);                     // 当前足端（机体系）
    
    for(int i(0); i<4; ++i){
        _posFeet2BGoal.col(i) = _G2B_RotMat * (_posFeetGlobalGoal.col(i) - _posBody);           //足端在机身坐标系{b}下相对于机身中心的目标位置坐标
        _velFeet2BGoal.col(i) = _G2B_RotMat * (_velFeetGlobalGoal.col(i) - _velBody);           //足端在机身坐标系{b}下相对于机身中心的目标速度
        // _velFeet2BGoal.col(i) = _G2B_RotMat * (_velFeetGlobalGoal.col(i) - _velBody - _B2G_RotMat * (skew(_lowState->getGyro()) * _posFeet2B.col(i)) );  //  c.f formula (6.12) 
    }
    
    _qGoal = vec12ToVec34(_robModel->getQ(_posFeet2BGoal, FrameType::BODY));                    //各个关节的目标角度
    _qdGoal = vec12ToVec34(_robModel->getQd(_posFeet2B, _velFeet2BGoal, FrameType::BODY));      //各个关节的目标角速度
}

