#ifndef BALANCECTRL_H
#define BALANCECTRL_H

#include "common/mathTypes.h"
#include "thirdParty/quadProgpp/QuadProg++.hh"
#include "common/bengineRobot.h"

#include "common/PyPlot.h"


class BalanceCtrl{
public:
    BalanceCtrl(double mass, Mat3 Ib, Mat6 S, double alpha, double beta);                   // 直接指定模型参数构造（适用于离线测试或非标准平台）
    BalanceCtrl(QuadrupedRobot *robModel);                                                  // 从机器人模型读取质量/惯量等参数的构造（主用法）
    // 输入期望线加速度、期望角加速度、机身姿态、足端相对机身位置、触地标志
    // 返回 3×4 的足端力矩阵（每列是一条腿的力，机体系/朝向与输入坐标一致）
    Vec34 calF(Vec3 ddPcd, Vec3 dWbd, RotMat rotM, Vec34 feetPos2B, VecInt4 contact);

    void setPyPlot(PyPlot *plot){_testPlot = plot;}

private:
    void calMatrixA(Vec34 feetPos2B, RotMat rotM, VecInt4 contact);                         // 构造 6×12 动力学矩阵 A
    void calVectorBd(Vec3 ddPcd, Vec3 dWbd, RotMat rotM);                                   // 构造 6 维动力学右端 b_d
    void calConstraints(VecInt4 contact);                                                   // 构造等式/不等式约束
    void solveQP();                                                                         // 调用 quadProg++ 求解

    Mat12 _G, _W, _U;                               // QP Hessian / 力幅值权重 / 力变化权重
    Mat6 _S;                                        // 动力学等式残差权重矩阵
    Mat3 _Ib;                                       //机器人惯性张量
    Vec6 _bd;                                       //动力学方程矩阵Bd
    Vec3 _g;                                        //重力加速度
    Vec3 _pcb;                                      // 质心在机体系的偏移
    Vec12 _F, _Fprev, _g0T;                         // 当前解、上一步解、QP 线性项（转置形式）
    double _mass, _alpha, _beta, _fricRatio;        //
    Eigen::MatrixXd _CE, _CI;                       // 等式/不等式约束矩阵（动态大小）
    Eigen::VectorXd _ce0, _ci0;                     // 等式/不等式约束右端
    Eigen::Matrix<double, 6 , 12> _A;               //动力学方程矩阵A
    Eigen::Matrix<double, 5 , 3 > _fricMat;         //摩擦四棱锥的不等式约束矩阵

    // quadProg++ 使用的数据结构
    quadprogpp::Matrix<double> G, CE, CI;
    quadprogpp::Vector<double> g0, ce0, ci0, x;

    PyPlot *_testPlot;

};

#endif  // BALANCECTRL_H