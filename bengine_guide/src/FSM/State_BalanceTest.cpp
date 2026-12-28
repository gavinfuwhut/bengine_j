#include "FSM/State_BalanceTest.h"

State_BalanceTest::State_BalanceTest(CtrlComponents *ctrlComp)
                  :FSMState(ctrlComp, FSMStateName::BALANCETEST, "balanceTest"),
                  _est(ctrlComp->estimator), _robModel(ctrlComp->robotModel), 
                  _balCtrl(ctrlComp->balCtrl), _contact(ctrlComp->contact){

    // 手柄映射范围（机身平移 ±5cm，高度 ±4cm，偏航 ±20°）
    _xMax = 0.05;               _xMin = -_xMax;
    _yMax = 0.05;               _yMin = -_yMax;
    _zMax = 0.04;               _zMin = -_zMax;
    _yawMax = 20 * M_PI / 180;  _yawMin = -_yawMax;

    // 位置 PD 增益（各向同性，150 和 25）
    _Kpp = Vec3(150, 150, 150).asDiagonal();
    _Kdp = Vec3(25, 25, 25).asDiagonal();

    // 姿态角：kpw=200，Kdw=30·I（对 roll/pitch/yaw 均匀）
    _kpw = 200;
    _Kdw = Vec3(30, 30, 30).asDiagonal();
}

void State_BalanceTest::changePD(){
    int Kpp,Kdp,Kpw,Kdw,Kps,Kds;
    Kpp=80+_lowState->Vmc_pd[0];    Kdp=15+_lowState->Vmc_pd[1];
    Kpw=100+_lowState->Vmc_pd[2];    Kdw=10+_lowState->Vmc_pd[3];
    _Kpp = Vec3(Kpp, Kpp, Kpp).asDiagonal();               // 位置 P 增益，用于机身平衡控制器
    _Kdp = Vec3(Kdp, Kdp, Kdp).asDiagonal();               //位置阻尼
    _kpw = Kpw;                                         // 姿态 P 增益
    _Kdw = Vec3(Kdw, Kdw, Kdw).asDiagonal();               //姿态阻尼
}

void State_BalanceTest::enter(){
    _pcdInit = _est->getPosition();             // 当前机身位置作为目标
    _pcd = _pcdInit;
    _RdInit = _lowState->getRotMat();           // 当前姿态作为目标

    _ctrlComp->setAllStance();
    _ctrlComp->ioInter->zeroCmdPanel();
}

void State_BalanceTest::run(){
    _userValue = _lowState->userValue;

    changePD();

    // ① 手柄 → 目标位置偏移（注意 y 与 lx 反号：手柄右是正 x 或正 y 的映射关系由上游约定）
    _pcd(0) = _pcdInit(0) + invNormalize(_userValue.ly, _xMin, _xMax);
    _pcd(1) = _pcdInit(1) - invNormalize(_userValue.lx, _yMin, _yMax);
    _pcd(2) = _pcdInit(2) + invNormalize(_userValue.ry, _zMin, _zMax);
    
    // ② 右摇杆 x 控制偏航
    float yaw = invNormalize(_userValue.rx, _yawMin, _yawMax);
    _Rd = rpyToRotMat(0, 0, yaw)*_RdInit;                               // 仅叠加 yaw 旋转，保持进入时 roll/pitch

    // ③ 读取当前机身状态
    _posBody = _est->getPosition();
    _velBody = _est->getVelocity();
    _B2G_RotMat = _lowState->getRotMat();
    _G2B_RotMat = _B2G_RotMat.transpose();

    // ④ 计算力矩并下发
    calcTau();

    _lowCmd->setStableGain();           // 稳定增益（设置关节点电机 kp/kd 为合适值）
    _lowCmd->set_torque(_tau);          // 下发 12 个关节力矩
    _lowCmd->set_position(_q);          // 同时给出当前关节位置（前馈/位置回环）
}

void State_BalanceTest::exit(){
    _ctrlComp->ioInter->zeroCmdPanel();
}

FSMStateName State_BalanceTest::checkChange(){
    if(_lowState->userCmd == UserCommand::L2_B){
        return FSMStateName::PASSIVE;
    }
    else if(_lowState->userCmd == UserCommand::L2_A){
        return FSMStateName::FIXEDSTAND;
    }
    else{
        return FSMStateName::BALANCETEST;
    }
}

void State_BalanceTest::calcTau(){
    // ① 位置 PD（加速度域）
    // ddPcd = Kp*(pcd - p) + Kd*(0 - v)
    _ddPcd = _Kpp*(_pcd - _posBody) + _Kdp * (Vec3(0, 0, 0) - _velBody);
    // ② 姿态 PD（误差用旋转矩阵的 exp/axis-angle 度量）
    // 旋转误差：_Rd * _G2B_RotMat = R_desired * R_actual^T（世界系）
    // rotMatToExp 返回旋转向量；正比于 -Δθ → 增大 kpw 时收敛更快
    // 角速度阻尼：当前世界系角速度（低层给出的 gyro global）
    _dWbd  = _kpw*rotMatToExp(_Rd*_G2B_RotMat) + _Kdw * (Vec3(0, 0, 0) - _lowState->getGyroGlobal());

    // ③ 取足端相对机身的世界朝向位置（BalanceCtrl 需要世界朝向的足端位姿）
    _posFeet2BGlobal = _est->getPosFeet2BGlobal();

    // ④ QP 力分配：BalanceCtrl 返回世界朝向、以机身为原点的足端力
    // 注意：这里对返回结果取负号
    _forceFeetGlobal = - _balCtrl->calF(_ddPcd, _dWbd, _B2G_RotMat, _posFeet2BGlobal, *_contact);

    // ⑤ 转到机体系（关节力矩计算需要在机体系表达的外力）
    _forceFeetBody = _G2B_RotMat * _forceFeetGlobal;

    // ⑥ 将足端力 → 关节力矩（静力学映射 τ = Jᵀ·F）
    _q = vec34ToVec12(_lowState->get_position());
    _tau = _robModel->getTau(_q, _forceFeetBody);
}