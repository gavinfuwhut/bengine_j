#ifndef ESTIMATOR_H
#define ESTIMATOR_H

#include <vector>
#include "common/bengineRobot.h"
#include "common/LowPassFilter.h"
// #include "Gait/WaveGenerator.h"
#include "message/LowlevelState.h"
#include "string"

#include "common/PyPlot.h"



class Estimator{
public:
    // 构造：robotModel(运动学模型), lowState(IMU/关节数据), contact(4足触地标志),
    //      phase(步态相位), dt(控制周期)；重载版本带 Qdig 过程噪声与 testName 用于调试
    Estimator(QuadrupedRobot *robotModel, LowlevelState* lowState, VecInt4 *contact, Vec4 *phase, double dt);
    Estimator(QuadrupedRobot *robotModel, LowlevelState* lowState, VecInt4 *contact, Vec4 *phase, double dt, Vec18 Qdig, std::string testName);
    ~Estimator();
    Vec3  getPosition();            //机器人中心当前位置,机身世界系位置 p
    Vec3  getVelocity();            //机器人中心当前速度,机身世界系速度 v
    Vec3  getFootPos(int i);        //第i号足端在世界坐标系下的位置,第 i 足端世界系位置
    Vec34 getFeetPos();             //所有足端的坐标,4 足世界系位置
    Vec34 getFeetVel();             //所有足端在世界坐标系下的速度向量,4 足世界系速度
    Vec34 getPosFeet2BGlobal();     //所有足端在世界坐标系下相对于机身中心的位置,4 足相对机身的世界系向量
    void run();                     // 每个控制周期调用一次：预测 + 更新 + 滤波


    void setPyPlot(PyPlot *plot){_testPlot = plot;}


private:
    void _initSystem();
                                // Linear System    线性系统
    Eigen::Matrix<double, 18, 1>  _xhat;            // The state of estimator, position(3)+velocity(3)+feet position(3x4)   位置(3) + 速度(3) + 四足位置(3×4) = 18 维
    Vec3 _u;                                        // The input of estimator                           输入项,输入世界系加速度
    Eigen::Matrix<double, 28,  1> _y;               // The measurement value of output y                测量输出，28 维,测量向量
    Eigen::Matrix<double, 28,  1> _yhat;            // The prediction of output y                       输出项,预测测量
    Eigen::Matrix<double, 18, 18> _A;               // The transtion matrix of estimator                系统矩阵,状态转移
    Eigen::Matrix<double, 18, 3>  _B;               // The input matrix                                 输入矩阵
    Eigen::Matrix<double, 28, 18> _C;               // The output matrix                                输出矩阵,观测矩阵

                                // Covariance Matrix    协方差矩阵
    Eigen::Matrix<double, 18, 18> _P;               // Prediction covariance                            预测协方差,后验协方差
    Eigen::Matrix<double, 18, 18> _Ppriori;         // Priori prediction covariance                     先验协方差
    Eigen::Matrix<double, 18, 18> _Q;               // Dynamic simulation covariance                    过程噪声协方差
    Eigen::Matrix<double, 28, 28> _R;               // Measurement covariance                           测量噪声协方差
    Eigen::Matrix<double, 18, 18> _QInit;           // Initial value of Dynamic simulation covariance   过程噪声初值
    Eigen::Matrix<double, 28, 28> _RInit;           // Initial value of Measurement covariance          测量噪声初值
    Vec18 _Qdig;                                    // adjustable process noise covariance              可调过程噪声对角线,（可调）
    Mat3 _Cu;                                       // The covariance of system input u                 输入噪声协方差（与 B·Cu·B^T 合成过程噪声）

                                // Output Measurement
    Eigen::Matrix<double, 12, 1>  _feetPos2Body;    // The feet positions to body, in the global coordinate     4 足相对机身位置（世界朝向）
    Eigen::Matrix<double, 12, 1>  _feetVel2Body;    // The feet velocity to body, in the global coordinate      4 足相对机身速度（世界朝向）
    Eigen::Matrix<double,  4, 1>  _feetH;           // The Height of each foot, in the global coordinate        4 足高度（世界系 z）
    Eigen::Matrix<double, 28, 28> _S;               // _S = C*P*C.T + R
    Eigen::PartialPivLU<Eigen::Matrix<double, 28, 28>> _Slu;    // _S.lu()                           S 的 LU 分解，用于求逆
    Eigen::Matrix<double, 28,  1> _Sy;              // _Sy = _S.inv() * (y - yhat)                   卡尔曼增益相关中间量
    Eigen::Matrix<double, 28, 18> _Sc;              // _Sc = _S.inv() * C
    Eigen::Matrix<double, 28, 28> _SR;              // _SR = _S.inv() * R
    Eigen::Matrix<double, 28, 18> _STC;             // _STC = (_S.transpose()).inv() * C
    Eigen::Matrix<double, 18, 18> _IKC;             // _IKC = I - KC

    RotMat _rotMatB2G;                              // Rotate Matrix: from body to global
    Vec3 _g;                                        // 重力加速度 (0,0,-9.81)
    Vec34 _feetPosGlobalKine, _feetVelGlobalKine;   // 运动学正解得到的足端位置/速度（世界朝向）

    LowlevelState* _lowState;
    QuadrupedRobot *_robModel;
    Vec4 *_phase;                                   // 步态相位
    VecInt4 *_contact;
    double _dt;
    double _trust;                                  // 由 phase 计算的“信任度”
    double _largeVariance;                          // 大噪声（腾空足的惩罚）

    // Low pass filters
    LPFilter *_vxFilter, *_vyFilter, *_vzFilter;    // 速度三轴低通

    // Tuning
    AvgCov *_RCheck;                                // 调试: 统计测量残差
    AvgCov *_uCheck;                                // 调试: 统计输入
    std::string _estName;

    PyPlot *_testPlot;


};

#endif  // ESTIMATOR_H