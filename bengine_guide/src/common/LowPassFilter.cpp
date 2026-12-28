#include "common/LowPassFilter.h"
#include <math.h>

LPFilter::LPFilter(double samplePeriod, double cutFrequency){
    // 模拟一阶低通：H(s) = 1/(1 + s/ωc)，ωc = 2π·fc
    // 双线性/前向近似后：w = 1 / (1 + 1/(2π·Ts·fc)) = α = Ts/(Ts + RC)
    _weight = 1.0 / ( 1.0 + 1.0/(2.0*M_PI * samplePeriod * cutFrequency) );
    _start  = false;        // 尚未初始化
}

void LPFilter::addValue(double newValue){
    if(!_start){
        _start = true;
        _pastValue = newValue;                                      // 第一次：直接用测量值初始化，避免从 0 缓慢爬升
    }
    _pastValue = _weight*newValue + (1-_weight)*_pastValue;         // y[n] = α·x[n] + (1-α)·y[n-1]
}

double LPFilter::getValue(){
    return _pastValue;              // 未初始化时 _pastValue 未定义，需保证先 addValue
}

void LPFilter::clear(){
    _start = false;                 // 下次 addValue 重新初始化（清空历史惯性）
}