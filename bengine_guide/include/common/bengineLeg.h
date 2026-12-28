#ifndef BENGINELEG_H
#define BENGINELEG_H

#include "common/mathTypes.h"
#include "common/enumClass.h"

class QuadrupedLeg{
public:
    // 构造函数：legID 决定左右侧符号，三个连杆长度，髋到机身中心的偏移向量
    QuadrupedLeg(int legID, float abadLinkLength, float hipLinkLength, 
                 float kneeLinkLength, Vec3 pHip2B);
    ~QuadrupedLeg(){}
    Vec3 calcPEe2H(Vec3 q);                                         // 正运动学：足端相对髋关节参考点(H)的位置
    Vec3 calcPEe2B(Vec3 q);                                         // 正运动学：足端相对机身中心(B)的位置
    Vec3 calcVEe(Vec3 q, Vec3 qd);                                  // 速度正运动学：vEe = J(q) * qd
    Vec3 calcQ(Vec3 pEe, FrameType frame);                          // 逆运动学：给定足端位置和参考系，求关节角
    Vec3 calcQd(Vec3 q, Vec3 vEe);                                  // 速度逆运动学：qd = J(q)^-1 * vEe
    Vec3 calcQd(Vec3 pEe, Vec3 vEe, FrameType frame);               // 位置+速度逆解（先IK再速度映射）
    Vec3 calcTau(Vec3 q, Vec3 force);                               // 关节力矩：tau = J(q)^T * force
    Mat3 calcJaco(Vec3 q);                                          // 3x3 雅可比矩阵
    Vec3 getHip2B(){return _pHip2B;}                                // 获取髋到机身偏移
protected:
    // 三条腿的解析逆解子函数（几何分解）
    float q1_ik(float py, float pz, float b2y);
    float q3_ik(float b3z, float b4z, float b);
    float q2_ik(float q1, float q3, float px, 
                float py, float pz, float b3z, float b4z);
    float _sideSign;                        // 左/右侧符号：0,2为-1；1,3为+1
    const float _abadLinkLength,            //侧摆连杆长度(从侧摆关节轴心到髋关节轴心的距离)
                _hipLinkLength,             //大腿长度（从髋关节到膝关节）
                _kneeLinkLength;            //小腿长度（从膝关节到足端）
    const Vec3 _pHip2B;                     //从髋关节参考点到机身坐标系的偏移向量((x, y, z) 在机身坐标系中的位置)
};

// 具体机型：Bengine 的腿，固定尺寸参数
class BengineLeg : public QuadrupedLeg{
public:
    BengineLeg(const int legID, const Vec3 pHip2B):
        QuadrupedLeg(legID, 0.1205, 0.3, 0.3, pHip2B){}
    ~BengineLeg(){}
};

#endif  // BENGINELEG_H