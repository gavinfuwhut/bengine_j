#include "FSM/State_SwingTest.h"
#include <cmath>

State_SwingTest::State_SwingTest(CtrlComponents *ctrlComp)
                :FSMState(ctrlComp, FSMStateName::SWINGTEST, "swingTest"){
    // 轨迹参数（可在构造函数里按机器人尺寸调整）
    _swingPeriod  = 2.0f;                 // 2s 一个周期
    _phaseRate    = 2.0f * M_PI / _swingPeriod;
    _stepLength   = 0.1f;                // 前后 ±5cm
    _swingHeight  = 0.12f;                // 抬腿 12cm
    _lateralAmp   = 0.03f;                // 侧向 ±3cm
    _phase        = 0.0f;
    _useTorque    = true;                // 默认纯位置控制，避免双环冲突

}

State_SwingTest::~State_SwingTest(){
    
}

void State_SwingTest::enter(){
    for(int i=0; i<4; i++){
        if(_ctrlComp->ctrlPlatform == CtrlPlatform::GAZEBO){
            _lowCmd->setSimStanceGain(i);
        }
        else if(_ctrlComp->ctrlPlatform == CtrlPlatform::REALROBOT){
            _lowCmd->setRealStanceGain(i);
        }
        _lowCmd->setZero_velocity(i);
        _lowCmd->setZero_torque(i);
    }
    // _lowCmd->setSwingGain(0);
    _lowCmd->setZeroGain(0);

    _Kp = Vec3(50, 50, 50).asDiagonal();
    _Kd = Vec3( 5,  5, 2).asDiagonal();

    // 用当前关节位置作为初始指令，避免切入跳变
    for(int i=0; i<12; i++){
        _lowCmd->motorCmd[i].position = _lowState->motorState[i].position;
    }

    _initFeetPos = _ctrlComp->robotModel->getFeet2BPositions(*_lowState, FrameType::HIP);
    _feetPos     = _initFeetPos;
    _initPos     = _initFeetPos.col(0);   // 0 号腿 HIP 系初始足端位置

    _posGoal     = _initPos;
    _phase       = 0.0f;

    _ctrlComp->setAllSwing();             // 1/2/3 腿柔顺，0 号腿由本状态控制
}

void State_SwingTest::changePD(){
    int Kpp,Kdp,Kpw,Kdw,Kps,Kds;
    Kpp=500+_lowState->Vmc_pd[0];    Kdp=50+_lowState->Vmc_pd[1];
    Kpw=500+_lowState->Vmc_pd[2];    Kdw=50+_lowState->Vmc_pd[3];
    Kps=500+_lowState->Vmc_pd[4];    Kds=50+_lowState->Vmc_pd[5];
    _Kp = Vec3(Kpp, Kpw, Kps).asDiagonal();               // 位置 P 增益，用于机身平衡控制器
    _Kd = Vec3(Kdp, Kdw, Kds).asDiagonal();               //位置阻尼

    // if(_ctrlComp->ctrlPlatform == CtrlPlatform::GAZEBO){
    //     _lowCmd->motorCmd[0].Kp = Kpw;
    //     _lowCmd->motorCmd[0].Kd = Kdw;
    //     for(int i=1; i<3; i++){
    //         _lowCmd->motorCmd[i].Kp = Kps;
    //         _lowCmd->motorCmd[i].Kd = Kds;
    //     }
    // }
    // else if(_ctrlComp->ctrlPlatform == CtrlPlatform::REALROBOT){
    //     _lowCmd->motorCmd[0].Kp = Kpw;
    //     _lowCmd->motorCmd[0].Kd = Kdw;
    //     for(int i=1; i<3; i++){
    //         _lowCmd->motorCmd[i].Kp = Kps;
    //         _lowCmd->motorCmd[i].Kd = Kds;

    //     }
    // }
}

void State_SwingTest::run(){
    _userValue = _lowState->userValue;

    changePD();
    // 自动轨迹：不再读摇杆
    _updateTrajectory();

    // 纯位置控制（IK）
    _positionCtrl();

    // 可选：叠加力控前馈（默认关闭，避免与位置环冲突）
    if(_useTorque){
        _torqueCtrl();
    }
}

void State_SwingTest::exit(){
    _ctrlComp->ioInter->zeroCmdPanel();
}

FSMStateName State_SwingTest::checkChange(){
    if(_lowState->userCmd == UserCommand::L2_B){
        return FSMStateName::PASSIVE;
    }
    else if(_lowState->userCmd == UserCommand::L2_A){
        return FSMStateName::FIXEDSTAND;
    }
    else{
        return FSMStateName::SWINGTEST;
    }
}

// ------------------------------------------------------------
// 足端轨迹：以 _initPos 为中心的椭圆/正弦摆动
//   x: 前后正弦（步长）
//   y: 侧向正弦（可选，0 则纯前后摆）
//   z: 抬腿用 |sin| 保证始终在地面以上
// 相位随 run() 累加，速度/加速度连续，适合 DEMO 与自动化测试
// ------------------------------------------------------------
void State_SwingTest::_updateTrajectory(){
    _phase += _phaseRate * 0.001f;        // 假设 run() 周期 ~1ms；若定时器不同请改
    if(_phase > 2.0f * M_PI){
        _phase -= 2.0f * M_PI;
    }

    float s = std::sin(_phase);
    float c = std::cos(_phase);

    // x：前后摆动
    _posGoal(0) = _initPos(0) -  _stepLength * s;
    // y：侧向微摆（c 相位差 90°）
    // _posGoal(1) = _initPos(1) + _lateralAmp * c;
    _posGoal(1) = _initPos(1);
    // z：抬腿，用 (1-cos)/2 保证 [0, swingHeight]，且只在摆动半周期抬起
    float lift = 0.5f * (1.0f - std::cos(_phase));   // 0 → 1 → 0
    _posGoal(2) = _initPos(2) + _swingHeight * lift;

    // 简单安全限幅（按机器人工作空间可调）
    _posGoal(0) = std::max(-0.50, std::min(0.50, _posGoal(0)));
    _posGoal(1) = std::max(-0.40, std::min(0.40, _posGoal(1)));
    _posGoal(2) = std::max(-0.5, std::min(0.0, _posGoal(2)));
    // std::cout << "值 " << _posGoal << ",   "<< _phase << std::endl;
    RFDfootpos = _posGoal;
}

void State_SwingTest::_positionCtrl(){
    _feetPos.col(0) = _posGoal;
    _targetPos = _ctrlComp->robotModel->getQ(_feetPos, FrameType::HIP);
    _lowCmd->set_position(_targetPos);
    // std::cout << "值 " << _posGoal << ",   "<< _phase << std::endl;
}

// 仅作为可选前馈：对 0 号腿做 PD 力→关节力矩
void State_SwingTest::_torqueCtrl(){
    Vec3 pos0 = _ctrlComp->robotModel->getFootPosition(*_lowState, 0, FrameType::HIP);
    Vec3 vel0 = _ctrlComp->robotModel->getFootVelocity(*_lowState, 0);

    Vec3 force0 = _Kp * (_posGoal - pos0) + _Kd * (-vel0);
    RF_force = force0;
    RFfootpos = pos0;

    Vec12 torque;
    torque.setZero();
    Mat3 jaco0 = _ctrlComp->robotModel->getJaco(*_lowState, 0);
    torque.segment(0, 3) = jaco0.transpose() * force0;
    RFtorque = torque.segment(0, 3);

    _lowCmd->set_torque(torque);
}