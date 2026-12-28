#include "Gait/WaveGenerator.h"
#include <iostream>
#include <sys/time.h>
#include <math.h>

WaveGenerator::WaveGenerator(double period, double stancePhaseRatio, Vec4 bias)
    : _period(period), _stRatio(stancePhaseRatio), _bias(bias)
{

    if ((_stRatio >= 1) || (_stRatio <= 0))
    {
        std::cout << "[ERROR] The stancePhaseRatio of WaveGenerator should between (0, 1)" << std::endl;
        exit(-1);
    }

    for (int i(0); i < bias.rows(); ++i)
    {
        if ((bias(i) > 1) || (bias(i) < 0))
        {
            std::cout << "[ERROR] The bias of WaveGenerator should between [0, 1]" << std::endl;
            exit(-1);
        }
    }

    _startT = getSystemTime();                  // 记录起始时刻(微秒)
    _contactPast.setZero();                     // 历史接触设为0
    _phasePast << 0.5, 0.5, 0.5, 0.5;           // 历史相位初始 0.5
    _statusPast = WaveStatus::SWING_ALL;        // 历史状态初始为全摆动（上电默认悬空）
}

WaveGenerator::~WaveGenerator()
{
}

//相位转换逻辑
void WaveGenerator::calcContactPhase(Vec4 &phaseResult, VecInt4 &contactResult, WaveStatus status)
{

    // ① 先按当前 status 与当前时间，计算“理想”的 phase/contact
    calcWave(_phase, _contact, status);

    // ② 若目标状态与上次状态不同，进入平滑切换流程
    if (status != _statusPast)
    {
        // 若还没有开始切换，先初始化 _switchStatus 为全1（所有腿都要参与切换判断）
        if (_switchStatus.sum() == 0)
        {
            _switchStatus.setOnes();
        }
        calcWave(_phasePast, _contactPast, _statusPast);        // 计算“上一次状态”下的 phase/contact，保存到 Past 变量

        // 两种特殊情形：全站立 ↔ 全摆动，直接强制旧状态以便立即完成切换
        if ((status == WaveStatus::STANCE_ALL) && (_statusPast == WaveStatus::SWING_ALL))
        {
            _contactPast.setOnes();
        }
        else if ((status == WaveStatus::SWING_ALL) && (_statusPast == WaveStatus::STANCE_ALL))
        {
            _contactPast.setZero();
        }
    }

    // ③ 逐腿检查：若当前计算状态与旧状态不同，则本拍仍采用旧值（保持平滑）
    if (_switchStatus.sum() != 0)
    {
        // 逐腿平滑切换
        for (int i(0); i < 4; ++i)
        {
            if (_contact(i) == _contactPast(i))
            {
                _switchStatus(i) = 0;            // 该腿状态一致 → 完成切换
            }
            else
            {
                _contact(i) = _contactPast(i);      // 保持旧状态
                _phase(i) = _phasePast(i);
            }
        }
        if (_switchStatus.sum() == 0)
        {
            _statusPast = status;                   // 所有腿切换完成，记录新状态
        }
    }

    phaseResult = _phase;
    contactResult = _contact;
}

//返回足端的触地时长Tstance
float WaveGenerator::getTstance()
{
    return _period * _stRatio;
}

//返回足端的腾空时长Tswing
float WaveGenerator::getTswing()
{
    return _period * (1 - _stRatio);
}

//返回步态周期P
float WaveGenerator::getT()
{
    return _period;
}

void WaveGenerator::calcWave(Vec4 &phase, VecInt4 &contact, WaveStatus status)
{
    if (status == WaveStatus::WAVE_ALL)
    {
        _passT = (double)(getSystemTime() - _startT) * 1e-6;            // 当前经过的时间（秒）：系统微秒时间戳 - 起点
        for (int i(0); i < 4; ++i)
        {
            _normalT(i) = fmod(_passT + _period - _period * _bias(i), _period) / _period;   // 归一化时间，bias 偏移后对 period 取模，使得各腿相位错开
            if (_normalT(i) < _stRatio)
            {
                contact(i) = 1;
                phase(i) = _normalT(i) / _stRatio;      // 映射到 [0,1)
            }
            else
            {
                contact(i) = 0;
                phase(i) = (_normalT(i) - _stRatio) / (1 - _stRatio);
            }
        }
    }
    else if (status == WaveStatus::SWING_ALL)
    {
        contact.setZero();
        phase << 0.5, 0.5, 0.5, 0.5;                    // 相位居中（半程，方便切回行走时不跳变）
    }
    else if (status == WaveStatus::STANCE_ALL)
    {
        contact.setOnes();
        phase << 0.5, 0.5, 0.5, 0.5;
    }
}