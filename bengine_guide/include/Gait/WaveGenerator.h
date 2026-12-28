#ifndef WAVEGENERATOR_H
#define WAVEGENERATOR_H

#include "common/mathTypes.h"
#include "common/timeMarker.h"
#include "common/enumClass.h"
#include <unistd.h>

#ifdef COMPILE_DEBUG
#include "common/PyPlot.h"
#endif  // COMPILE_DEBUG

/*generate linear wave, [0, 1]*/        //生成四足机器人的步态相位和接触状态，采用摆线步态规划
class WaveGenerator{
public:
    // period: 步态周期(秒)；stancePhaseRatio: 支撑相比例(0,1)；bias: 4腿相位偏移
    WaveGenerator(double period, double stancePhaseRatio, Vec4 bias);     
    ~WaveGenerator();
    // 主接口：根据当前 status 计算每条腿的 phase ∈[0,1] 与 contact∈{0,1}
    // 内部包含从上次状态到本次状态的平滑过渡逻辑
    void calcContactPhase(Vec4 &phaseResult, VecInt4 &contactResult, WaveStatus status);        //相位转换逻辑
    float getTstance();                                                                         //返回足端的触地时长Tstance
    float getTswing();                                                                          //返回足端的腾空时长Tswing
    float getT();
private:
    void calcWave(Vec4 &phase, VecInt4 &contact, WaveStatus status);                            // 纯计算，无过渡处理

    double _period;                     // 步态周期（秒）
    double _stRatio;                    // 站立相比例（0-1），触地系数
    Vec4 _bias;                         // 各腿相位偏移（0-1）

    Vec4 _normalT;                      // 各腿当前相位（0-1），// 各腿归一化时间
    Vec4 _phase, _phasePast;
    VecInt4 _contact, _contactPast;     // 各腿接触状态（1=支撑，0=摆动）
    VecInt4 _switchStatus;              // 1: switching, 0: do not switch
    WaveStatus _statusPast;

    double _passT;                      // unit: second，// 当前累计时间 (s)
    long long _startT;                  // unit: us
#ifdef COMPILE_DEBUG
    PyPlot _testPlot;
#endif  // COMPILE_DEBUG

};

#endif  // WAVEGENERATOR_H