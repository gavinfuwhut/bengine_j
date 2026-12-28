#ifndef GAITGENERATOR_H
#define GAITGENERATOR_H

#include "Gait/WaveGenerator.h"
#include "Gait/FeetEndCal.h"

#ifdef COMPILE_DEBUG
#include <common/PyPlot.h>
#endif  // COMPILE_DEBUG

/*cycloid gait*/
class GaitGenerator{
public:
    GaitGenerator(CtrlComponents *ctrlComp);
    ~GaitGenerator();
    void setGait(Vec2 vxyGoalGlobal, float dYawGoal, float gaitHeight);     // 每拍由控制器设置：目标世界系水平速度、目标偏航角速度、摆动腿抬腿高度
    void run(Vec34 &feetPos, Vec34 &feetVel);                               // 主计算：输出 4 条腿的世界系足端位置与速度（3×4 矩阵，各列一条腿）
    Vec3 getFootPos(int i);     // 可单独查询某条腿的位置（内部用相同摆线公式）
    Vec3 getFootVel(int i);     // 可单独查询某条腿的速度（内部用相同摆线公式）
    void restart();             // 重置：把起始位置重新对齐当前足端，目标速度清零
private:
    // 摆线位置/速度公式（xy 与 z 分开）
    float cycloidXYPosition(float startXY, float endXY, float phase);
    float cycloidXYVelocity(float startXY, float endXY, float phase);
    float cycloidZPosition(float startZ, float height, float phase);
    float cycloidZVelocity(float height, float phase);

    WaveGenerator *_waveG;                      // 提供 phase/contact 与 Tswing
    Estimator *_est;                            // 提供机身位置与足端估计位置
    FeetEndCal *_feetCal;                       // 摆动落足点规划
    QuadrupedRobot *_robModel;
    LowlevelState *_state;
    float _gaitHeight;                          // 摆动腿抬腿高度
    Vec2 _vxyGoal;                              // 目标世界系水平速度
    float _dYawGoal;                            // 目标世界系偏航角速度
    Vec4 *_phase, _phasePast;                   // 当前/上一拍相位（引用 WaveGenerator 的相位）
    VecInt4 *_contact;                          // 触地标志（引用）
    Vec34 _startP, _endP, _idealP, _pastP;      // 起始/结束/理想/上一拍位置
    bool _firstRun;

#ifdef COMPILE_DEBUG
    PyPlot _testGaitPlot;
#endif  // COMPILE_DEBUG

};

#endif  // GAITGENERATOR_H