#include "control/BalanceCtrl.h"
#include "common/mathTools.h"
#include "common/timeMarker.h"

BalanceCtrl::BalanceCtrl(double mass, Mat3 Ib, Mat6 S, double alpha, double beta)
            : _mass(mass), _Ib(Ib), _S(S), _alpha(alpha), _beta(beta){
    _Fprev.setZero();
    _g << 0, 0, -9.81;
    _fricRatio = 0.3;
    _fricMat <<  1,  0, _fricRatio,
                -1,  0, _fricRatio,
                 0,  1, _fricRatio,
                 0, -1, _fricRatio,
                 0,  0, 1;
}

BalanceCtrl::BalanceCtrl(QuadrupedRobot *robModel){
    Vec6 s;
    Vec12 w, u;

    _mass = robModel->getRobMass();                     //机器人总质量-简化模型
    _pcb = robModel->getPcb();                          // 质心偏移
    _Ib = robModel->getRobInertial();                   //机器人惯性张量
    _g << 0, 0, -9.81;                                  //重力加速度

    w << 10, 10, 4, 10, 10, 4, 10, 10, 4, 10, 10, 4;    // 4 条腿×3 轴的力幅值权重
    u << 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3;            // 4 条腿×3 轴的力变化权重
    _alpha = 0.001;                                     //权重矩阵W的系数，// 力幅值权重 α
    _beta  = 0.1;                                       //权重矩阵U的系数，// 力变化权重 β
    _fricRatio = 0.4;                                   //地面与足端之间的摩擦系数，// 摩擦系数

    s << 20, 20, 50, 450, 450, 450;                     // 动力学残差权重：力和力矩（角向权重大很多）

    _S = s.asDiagonal();                                //
    _W = w.asDiagonal();
    _U = u.asDiagonal();
    
    _Fprev.setZero();                                   //上一步的足端力
    _fricMat <<  1,  0, _fricRatio,                     //摩擦四棱锥的不等式约束矩阵
                -1,  0, _fricRatio,
                 0,  1, _fricRatio,
                 0, -1, _fricRatio,
                 0,  0, 1;
}

Vec34 BalanceCtrl::calF(Vec3 ddPcd, Vec3 dWbd, RotMat rotM, Vec34 feetPos2B, VecInt4 contact){
    calMatrixA(feetPos2B, rotM, contact);       //计算矩阵A          
    calVectorBd(ddPcd, dWbd, rotM);             //计算矩阵Bd
    calConstraints(contact);                    // 构造等式/不等式约束

    _G = _A.transpose()*_S*_A + _alpha*_W + _beta*_U;                   // QP Hessian：A^T·S·A + α·W + β·U
    _g0T = -_bd.transpose()*_S*_A - _beta*_Fprev.transpose()*_U;        // QP 线性项：-b_d^T·S·A - β·Fprev^T·U

    solveQP();                                  //求解代价函数

    _Fprev = _F;                                // 保存上一拍解用于下一步平滑项
    return vec12ToVec34(_F);
    
}

void BalanceCtrl::calMatrixA(Vec34 feetPos2B, RotMat rotM, VecInt4 contact){
    for(int i(0); i < 4; ++i){
        _A.block(0, 3*i, 3, 3) = I3;                                    // 力系数：单位矩阵
        _A.block(3, 3*i, 3, 3) = skew(feetPos2B.col(i) - rotM*_pcb);    // 力矩系数：r × F
    }
}

void BalanceCtrl::calVectorBd(Vec3 ddPcd, Vec3 dWbd, RotMat rotM){
    _bd.head(3) = _mass * (ddPcd - _g);                     // F_total = m(ä_d - g)
    _bd.tail(3) = (rotM * _Ib * rotM.transpose()) * dWbd;   // τ_total = R I R^T ω̇_d
}

void BalanceCtrl::calConstraints(VecInt4 contact){
    int contactLegNum = 0;
    for(int i(0); i<4; ++i){
        if(contact(i) == 1){
            contactLegNum += 1;                              // 统计触地腿数量
        }
    }

    _CI.resize(5*contactLegNum, 12);                        // 不等式：每条触地腿 5 个约束
    _ci0.resize(5*contactLegNum);                           // 全部为 0（齐次不等式）
    _CE.resize(3*(4 - contactLegNum), 12);                  // 等式：每条摆动腿 3 个约束 F_i = 0
    _ce0.resize(3*(4 - contactLegNum));

    _CI.setZero();
    _ci0.setZero();
    _CE.setZero();
    _ce0.setZero();

    int ceID = 0;
    int ciID = 0;
    for(int i(0); i<4; ++i){
        if(contact(i) == 1){
            _CI.block(5*ciID, 3*i, 5, 3) = _fricMat;        // 放置 5×3 摩擦矩阵到第 i 腿列
            ++ciID;
        }else{
            _CE.block(3*ceID, 3*i, 3, 3) = I3;              // 摆动腿 F_i = 0
            ++ceID;
        }
    }
}

void BalanceCtrl::solveQP(){
    int n = _F.size();                                      // 12（12 个力分量）
    int m = _ce0.size();                                    // 等式约束数
    int p = _ci0.size();                                    // 不等式约束数

    // quadProg++ 接口约定：
    // G 需为 n×n；CE 为 n×m（列是约束向量）；CI 为 n×p；g0 为 n
    G.resize(n, n);
    CE.resize(n, m);
    CI.resize(n, p);
    g0.resize(n);
    ce0.resize(m);
    ci0.resize(p);
    x.resize(n);

    // 逐元素拷贝
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) {
            G[i][j] = _G(i, j);
        }
    }

    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < m; ++j) {
            CE[i][j] = (_CE.transpose())(i, j);
        }
    }

    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < p; ++j) {
            CI[i][j] = (_CI.transpose())(i, j);
        }
    }

    for (int i = 0; i < n; ++i) {
        g0[i] = _g0T[i];
    }

    for (int i = 0; i < m; ++i) {
        ce0[i] = _ce0[i];
    }

    for (int i = 0; i < p; ++i) {
        ci0[i] = _ci0[i];
    }

    double value = solve_quadprog(G, g0, CE, ce0, CI, ci0, x);

    for (int i = 0; i < n; ++i) {
        _F[i] = x[i];
    }
    // std::cout << "值 " << x << ",   "<< value << std::endl;
}