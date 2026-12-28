#ifndef MATHTOOLS_H
#define MATHTOOLS_H

#include <stdio.h>
#include <iostream>
#include "common/mathTypes.h"

/*****************************************************************************************************/
/*********     ***基础标量运算：通用的 max、min、saturation（限幅）、killZeroOffset（死区清零）***     ********************/
/*****************************************************************************************************/


// 1. 通用取最大值（支持不同类型的两个输入，返回类型与第一个参数一致）
template<typename T1, typename T2>
inline T1 max(const T1 a, const T2 b){
	return (a > b ? a : b);
}
// 2. 通用取最小值
template<typename T1, typename T2>
inline T1 min(const T1 a, const T2 b){
	return (a < b ? a : b);
}
// 3. 饱和限幅函数：将标量 a 限制在 Vec2 limits 表示的区间内
// 注意：不要求 limits(0) < limits(1)，内部会自动判断上下限
template<typename T>
inline T saturation(const T a, Vec2 limits){
    T lowLim, highLim;
    if(limits(0) > limits(1)){
        lowLim = limits(1);
        highLim= limits(0);
    }else{
        lowLim = limits(0);
        highLim= limits(1);
    }

    if(a < lowLim){
        return lowLim;
    }
    else if(a > highLim){
        return highLim;
    }
    else{
        return a;
    }
}

// 4. 死区消除：如果 a 的绝对值小于 limit，则置零（常用于消除传感器微小零漂或手柄死区）
template<typename T0, typename T1>
inline T0 killZeroOffset(T0 a, const T1 limit){
    if((a > -limit) && (a < limit)){
        a = 0;
    }
    return a;
}


/*****************************************************************************************************/
/*********     ***数值映射与窗函数：invNormalize（区间映射）、windowFunc（平滑窗函数，常用于足端轨迹规划）***     ********************/
/*****************************************************************************************************/


// 5. 反向归一化/线性映射：
// 将 value 从 [minLim, maxLim]（默认[-1, 1]）映射到 [min, max] 区间
template<typename T0, typename T1, typename T2>
inline T1 invNormalize(const T0 value, const T1 min, const T2 max, const double minLim = -1, const double maxLim = 1){
	return (value-minLim)*(max-min)/(maxLim-minLim) + min;
}

// 6. 梯形窗函数（带平滑过渡的矩形窗）：
// 常用于摆动腿轨迹规划中，使抬腿/落腿高度变化平滑，避免速度突变
// x: 输入相位 [0, xRange]
// windowRatio: 上升/下降沿占总区间的比例，要求 (0, 0.5)
// xRange, yRange: 输入和输出的幅值范围
template<typename T>
inline T windowFunc(const T x, const T windowRatio, const T xRange=1.0, const T yRange=1.0){
    if((x < 0)||(x > xRange)){
        std::cout << "[ERROR][windowFunc] The x=" << x << ", which should between [0, xRange]" << std::endl;
    }
    if((windowRatio <= 0)||(windowRatio >= 0.5)){
        std::cout << "[ERROR][windowFunc] The windowRatio=" << windowRatio << ", which should between [0, 0.5]" << std::endl;
    }

    if(x/xRange < windowRatio){
        return x * yRange / (xRange * windowRatio);
    }
    else if(x/xRange > 1 - windowRatio){
        return yRange * (xRange - x)/(xRange * windowRatio);
    }
    else{
        return yRange;
    }
}


/*****************************************************************************************************/
/*********     ***滑动平均与协方差统计：updateAverage、updateCovariance、updateAvgCov。***     ********************/
/*****************************************************************************************************/


// 7. 递推增量式平均值更新（滑动平均）：
// 新均值 = 旧均值 + (新值 - 旧均值) / n
// n 为当前累计样本数
template<typename T1, typename T2>
inline void updateAverage(T1 &exp, T2 newValue, double n){
    if(exp.rows()!=newValue.rows()){
        std::cout << "The size of updateAverage is error" << std::endl;
        exit(-1);
    }
    if(fabs(n - 1) < 0.001){
        exp = newValue;
    }else{
        exp = exp + (newValue - exp)/n;
    }
}

// 8. 递推增量式协方差更新（Welford 算法的矩阵形式）：
// cov = cov*(n-1)/n + (newValue-expPast)*(newValue-expPast)^T*(n-1)/(n*n)
// 注意：传入的 expPast 必须是更新前的旧均值！
template<typename T1, typename T2, typename T3>
inline void updateCovariance(T1 &cov, T2 expPast, T3 newValue, double n){
    if( (cov.rows()!=cov.cols()) || (cov.rows() != expPast.rows()) || (expPast.rows()!=newValue.rows())){
        std::cout << "The size of updateCovariance is error" << std::endl;
        exit(-1);
    }
    if(fabs(n - 1) < 0.1){
        cov.setZero();
    }else{
        cov = cov*(n-1)/n + (newValue-expPast)*(newValue-expPast).transpose()*(n-1)/(n*n);
    }
}

// 9. 同时更新协方差和均值：
// 注释强调：必须先更新协方差，再更新均值，否则协方差计算会用到错误的均值
template<typename T1, typename T2, typename T3>
inline void updateAvgCov(T1 &cov, T2 &exp, T3 newValue, double n){
    // The order matters!!! covariance first!!!
    updateCovariance(cov, exp, newValue, n);
    updateAverage(exp, newValue, n);
}


/*****************************************************************************************************/
/*********         ***旋转与坐标变换：
                                    基本绕轴旋转矩阵：rotx, roty, rotz
                                    反对称矩阵（叉乘矩阵）：skew
                                    欧拉角与旋转矩阵互转：rpyToRotMat, rotMatToRPY
                                    四元数与旋转矩阵互转：quatToRotMat
                                    旋转矩阵转指数坐标（旋转向量）：rotMatToExp ***     ********************/
/*****************************************************************************************************/


// 10. 绕 X 轴旋转矩阵
inline RotMat rotx(const double &theta) {
    double s = std::sin(theta);
    double c = std::cos(theta);

    RotMat R;
    R << 1, 0, 0, 0, c, -s, 0, s, c;
    return R;
}

// 11. 绕 Y 轴旋转矩阵
inline RotMat roty(const double &theta) {
    double s = std::sin(theta);
    double c = std::cos(theta);

    RotMat R;
    R << c, 0, s, 0, 1, 0, -s, 0, c;
    return R;
}

// 12. 绕 Z 轴旋转矩阵
inline RotMat rotz(const double &theta) {
    double s = std::sin(theta);
    double c = std::cos(theta);

    RotMat R;
    R << c, -s, 0, s, c, 0, 0, 0, 1;
    return R;
}

// 13. 二维反对称矩阵（用于平面叉乘：skew(w) * v = w × v）
inline Mat2 skew(const double& w){
    Mat2 mat; mat.setZero();
    mat(0, 1) = -w;
    mat(1, 0) =  w;
    return mat;
}

// 14. 三维反对称矩阵（用于三维向量叉乘：skew(v) * u = v × u）
inline Mat3 skew(const Vec3& v) {
    Mat3 m;
    m << 0, -v(2), v(1),
            v(2), 0, -v(0),
            -v(1), v(0), 0;
    return m;
}

// 15. 欧拉角(RPY: roll, pitch, yaw) 转旋转矩阵
// 采用内旋/外旋约定：R = Rz(yaw) * Ry(pitch) * Rx(roll)
inline RotMat rpyToRotMat(const double& row, const double& pitch, const double& yaw) {
    RotMat m = rotz(yaw) * roty(pitch) * rotx(row);
    return m;
}

// 16. 旋转矩阵转 RPY 欧拉角（适用于非奇异姿态，pitch ≠ ±90°）
inline Vec3 rotMatToRPY(const Mat3& R) {
    Vec3 rpy;
    rpy(0) = atan2(R(2,1),R(2,2));
    rpy(1) = asin(-R(2,0));
    rpy(2) = atan2(R(1,0),R(0,0));
    return rpy;
}

// 17. 四元数转旋转矩阵
// 注意：此处四元数顺序为 [w, x, y, z]（即 e0 为实部）
inline RotMat quatToRotMat(const Quat& q) {
    double e0 = q(0);
    double e1 = q(1);
    double e2 = q(2);
    double e3 = q(3);

    RotMat R;
    R << 1 - 2 * (e2 * e2 + e3 * e3), 2 * (e1 * e2 - e0 * e3),
            2 * (e1 * e3 + e0 * e2), 2 * (e1 * e2 + e0 * e3),
            1 - 2 * (e1 * e1 + e3 * e3), 2 * (e2 * e3 - e0 * e1),
            2 * (e1 * e3 - e0 * e2), 2 * (e2 * e3 + e0 * e1),
            1 - 2 * (e1 * e1 + e2 * e2);
    return R;
}

// 18. 旋转矩阵转旋转向量（轴角/指数坐标 exp）
// 角度 theta 由 trace(R) = 1 + 2cos(theta) 求得
inline Vec3 rotMatToExp(const RotMat& rm){
    double cosValue = rm.trace()/2.0-1/2.0;
    if(cosValue > 1.0f){
        cosValue = 1.0f;
    }else if(cosValue < -1.0f){
        cosValue = -1.0f;
    }

    double angle = acos(cosValue);
    Vec3 exp;
    if (fabs(angle) < 1e-5){
        exp=Vec3(0,0,0);
    }
    else if (fabs(angle - M_PI) < 1e-5){
        exp = angle * Vec3(rm(0,0)+1, rm(0,1), rm(0,2)) / sqrt(2*(1+rm(0, 0)));
    }
    else{
        exp=angle/(2.0f*sin(angle))*Vec3(rm(2,1)-rm(1,2),rm(0,2)-rm(2,0),rm(1,0)-rm(0,1));
    }
    return exp;
}


/*****************************************************************************************************/
/*********     ***齐次变换矩阵与齐次向量：homoMatrix, homoMatrixInverse, homoVec, noHomoVec***     ********************/
/*****************************************************************************************************/


// 19. 构造齐次变换矩阵 (4x4)：由位置 p 和旋转矩阵 m 构造
inline HomoMat homoMatrix(Vec3 p, RotMat m){
    HomoMat homoM;
    homoM.setZero();
    homoM.topLeftCorner(3, 3) = m;
    homoM.topRightCorner(3, 1) = p;
    homoM(3, 3) = 1;
    return homoM;
}

// 20. 构造齐次变换矩阵：由位置 p 和四元数 q 构造
inline HomoMat homoMatrix(Vec3 p, Quat q){
    HomoMat homoM;
    homoM.setZero();
    homoM.topLeftCorner(3, 3) = quatToRotMat(q);
    homoM.topRightCorner(3, 1) = p;
    homoM(3, 3) = 1;
    return homoM;
}

// 21. 刚体齐次变换矩阵求逆（利用 R 的正交性简化计算）
// T^-1 = [R^T, -R^T * p; 0, 1]
inline HomoMat homoMatrixInverse(HomoMat homoM){
    HomoMat homoInv;
    homoInv.setZero();
    homoInv.topLeftCorner(3, 3) = homoM.topLeftCorner(3, 3).transpose();
    homoInv.topRightCorner(3, 1) = -homoM.topLeftCorner(3, 3).transpose() * homoM.topRightCorner(3, 1);
    homoInv(3, 3) = 1;
    return homoInv;
}

// 22. 三维向量齐次化：在末尾添加 1 变成四维向量
//  add 1 at the end of Vec3
inline Vec4 homoVec(Vec3 v3){
    Vec4 v4;
    v4.block(0, 0, 3, 1) = v3;
    v4(3) = 1;
    return v4;
}

// 23. 四维齐次向量去齐次化：截取前三维
//  remove 1 at the end of Vec4
inline Vec3 noHomoVec(Vec4 v4){
    Vec3 v3;
    v3 = v4.block(0, 0, 3, 1);
    return v3;
}

// 24. 在线统计类 AvgCov：
// 用于在调试阶段统计某些状态量的均值和协方差（跳过前 waitCount 个过渡样本）
// Calculate average value and covariance
class AvgCov{
public:
    AvgCov(unsigned int size, std::string name, bool avgOnly=false, unsigned int showPeriod=1000, unsigned int waitCount=5000, double zoomFactor=10000)
            :_size(size), _showPeriod(showPeriod), _waitCount(waitCount), _zoomFactor(zoomFactor), _valueName(name), _avgOnly(avgOnly) {
        _exp.resize(size);
        _cov.resize(size, size);
        _defaultWeight.resize(size, size);
        _defaultWeight.setIdentity();
        _measureCount = 0;
    }
    void measure(VecX newValue){
        ++_measureCount;

        if(_measureCount > _waitCount){
            updateAvgCov(_cov, _exp, newValue, _measureCount-_waitCount);
            if(_measureCount % _showPeriod == 0){
                std::cout << "******" << _valueName << " measured count: " << _measureCount-_waitCount << "******" << std::endl;
                std::cout << _zoomFactor << " Times Average of " << _valueName << std::endl << (_zoomFactor*_exp).transpose() << std::endl;
                if(!_avgOnly){
                    std::cout << _zoomFactor << " Times Covariance of " << _valueName << std::endl << _zoomFactor*_cov << std::endl;
                }
            }
        }
    }
private:
    VecX _exp;
    MatX _cov;
    MatX _defaultWeight;
    bool _avgOnly;
    unsigned int _size;
    unsigned int _measureCount;
    unsigned int _showPeriod;
    unsigned int _waitCount;
    double _zoomFactor;
    std::string _valueName;
};

#endif  // MATHTOOLS_H