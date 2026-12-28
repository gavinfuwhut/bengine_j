#ifndef PYPLOT_H
#define PYPLOT_H

#include <map>
#include <thread>
#include <vector>
#include <string>
#include <set>                      // ← 必须加，_inited3D 需要
#include <mutex>                    // ← 线程安全
#include <eigen3/Eigen/Dense>
#include <iostream>
#include "thirdParty/matplotlibcpp.h"
#include "common/timeMarker.h"

namespace plt = matplotlibcpp;

struct Curve{
    std::vector<double> x;
    std::vector<double> y;
    std::vector<double> z;          // 3D 用；2D 时为空
};

struct Plot{
    std::vector<Curve*> curves;
    std::vector<std::string> labels;
    std::string plotName;
    int curveCount;
    bool is3D = false;

    std::map<std::string, int> curveName2ID;

    Plot(std::string name, int count, std::vector<std::string> labelVec, bool is3d = false)
        :plotName(name), curveCount(count), labels(labelVec), is3D(is3d){
        for(int i(0); i < count; ++i){
            curveName2ID.insert(std::pair<std::string, int>(labels[i], i));
            curves.push_back(new Curve());
        }
    }
    ~Plot(){
        for(int i(0); i < curveCount; ++i) delete curves[i];
    }
    double getX(long long startT){
        return (double)(getSystemTime() - startT) * 1e-6;
    }
};

class PyPlot{
public:
    PyPlot();
    ~PyPlot();
    void DePlot();

    // 2D 建图
    void addPlot(const std::string& plotName, int curveCount,
                 const std::vector<std::string>& labelVec);
    void addPlot(const std::string& plotName, int curveCount);

    // 3D 建图
    void addPlot3D(const std::string& plotName, int curveCount,
                   const std::vector<std::string>& labelVec);
    void addPlot3D(const std::string& plotName, int curveCount);

    // 2D 显示（实时刷新：固定 figure 编号 + clf + 重画）
    void showPlot(const std::string& plotName);
    void showPlot(const std::vector<std::string>& plotNameVec);
    void showPlotAll();

    // 3D 显示（实时刷新：首次 clf 建轴，后续 cla 复用）
    void showPlot3D(const std::string& plotName);
    void showPlot3D(const std::vector<std::string>& plotNameVec);

    // 2D 加帧
    void addFrame(const std::string& plotName, double value);
    void addFrame(const std::string& plotName, double x, double value);
    template <typename T> void addFrame(const std::string& plotName, T* valueArray);
    template <typename T> void addFrame(const std::string& plotName, double x, T* valueArray);
    template <typename T> void addFrame(const std::string& plotName, const Eigen::MatrixBase<T>& vec);
    template <typename T> void addFrame(const std::string& plotName, double x, const Eigen::MatrixBase<T>& vec);
    template <typename T> void addFrame(const std::string& plotName, const std::vector<T>& vec);
    template <typename T> void addFrame(const std::string& plotName, double x, const std::vector<T>& vec);
    template <typename T> void addFrame(const std::string& plotName,
                                        const Eigen::MatrixBase<T>& xVec,
                                        const Eigen::MatrixBase<T>& yVec);

    // 3D 加帧：单曲线一个 (x,y,z) 点
    void addFrame3D(const std::string& plotName, double x, double y, double z);
    // 3D 加帧：多曲线，每条一个点（xVec/yVec/zVec 长度 >= curveCount）
    template <typename T>
    void addFrame3D(const std::string& plotName,
                    const Eigen::MatrixBase<T>& xVec,
                    const Eigen::MatrixBase<T>& yVec,
                    const Eigen::MatrixBase<T>& zVec);

private:
    void _checkStart();
    int _plotCount = 0;
    std::map<std::string, int> _plotName2ID;
    std::vector<Plot*> _plots;
    std::set<std::string> _inited3D;      // 已建 3D 轴的图名
    Plot* _getPlotPtr(const std::string& plotName);
    bool start;
    long long startT;
    std::mutex _mtx;                      // 保护 _plots/_plotName2ID/_inited3D
};

// ============ 构造/析构 ============
inline PyPlot::PyPlot(){ start = false; }

inline PyPlot::~PyPlot(){
    for(auto* p : _plots) delete p;
    _plots.clear();
}

inline void PyPlot::DePlot(){
    std::lock_guard<std::mutex> lk(_mtx);
    for(auto* p : _plots) delete p;
    _plots.clear();
    _plotName2ID.clear();
    _inited3D.clear();
    _plotCount = 0;
    start = false;
}

inline void PyPlot::_checkStart(){
    if(!start){
        start = true;
        startT = getSystemTime();
    }
}

inline Plot* PyPlot::_getPlotPtr(const std::string& plotName){
    auto it = _plotName2ID.find(plotName);
    if(it == _plotName2ID.end()){
        std::cout << "[ERROR] Plot " << plotName << " does not exist" << std::endl;
        exit(-1);
    }
    return _plots[it->second];
}

// ============ 2D 建图 ============
inline void PyPlot::addPlot(const std::string& plotName, int curveCount,
                            const std::vector<std::string>& labelVec){
    if((int)labelVec.size() != curveCount){
        std::cout << "[ERROR] labelVec size mismatch for " << plotName << std::endl;
        exit(-1);
    }
    std::lock_guard<std::mutex> lk(_mtx);
    if(_plotName2ID.count(plotName) == 0){
        _plotName2ID.insert({plotName, _plotCount});
        ++_plotCount;
        _plots.push_back(new Plot(plotName, curveCount, labelVec, false));
    }else{
        std::cout << "[ERROR] Already has same Plot: " << plotName << std::endl;
        exit(-1);
    }
}

inline void PyPlot::addPlot(const std::string& plotName, int curveCount){
    std::vector<std::string> label;
    for(int i(0); i < curveCount; ++i) label.push_back(std::to_string(i+1));
    addPlot(plotName, curveCount, label);
}

// ============ 3D 建图 ============
inline void PyPlot::addPlot3D(const std::string& plotName, int curveCount,
                              const std::vector<std::string>& labelVec){
    if((int)labelVec.size() != curveCount){
        std::cout << "[ERROR] labelVec size mismatch for " << plotName << std::endl;
        exit(-1);
    }
    std::lock_guard<std::mutex> lk(_mtx);
    if(_plotName2ID.count(plotName) == 0){
        _plotName2ID.insert({plotName, _plotCount});
        ++_plotCount;
        _plots.push_back(new Plot(plotName, curveCount, labelVec, true));
    }else{
        std::cout << "[ERROR] Already has same Plot: " << plotName << std::endl;
        exit(-1);
    }
}

inline void PyPlot::addPlot3D(const std::string& plotName, int curveCount){
    std::vector<std::string> label;
    for(int i(0); i < curveCount; ++i) label.push_back(std::to_string(i+1));
    addPlot3D(plotName, curveCount, label);
}

// ============ 2D 显示（实时刷新）============
inline void PyPlot::showPlot(const std::string& plotName){
    std::lock_guard<std::mutex> lk(_mtx);
    Plot* plot = _getPlotPtr(plotName);
    int figId = _plotName2ID.at(plotName) + 1;
    plt::figure(figId);
    plt::clf();
    plt::title(plot->plotName);
    for(int i(0); i < plot->curveCount; ++i){
        plt::named_plot(plot->labels[i], plot->curves[i]->x, plot->curves[i]->y);
    }
    plt::legend();
    plt::grid(true);
}

inline void PyPlot::showPlot(const std::vector<std::string>& plotNameVec){
    for(const auto& name : plotNameVec){
        showPlot(name);          // 复用单图逻辑，避免重复代码
    }
}

inline void PyPlot::showPlotAll(){
    std::lock_guard<std::mutex> lk(_mtx);
    for(int i(0); i < _plotCount; ++i){
        Plot* plot = _plots[i];
        if(plot->is3D) continue;
        int figId = i + 1;
        plt::figure(figId);
        plt::clf();
        plt::title(plot->plotName);
        for(int j(0); j < plot->curveCount; ++j)
            plt::named_plot(plot->labels[j], plot->curves[j]->x, plot->curves[j]->y);
        plt::legend();
        plt::grid(true);
    }
}

// ============ 3D 显示（实时刷新，cla 复用 axes）============
inline void PyPlot::showPlot3D(const std::string& plotName){
    std::lock_guard<std::mutex> lk(_mtx);
    Plot* plot = _getPlotPtr(plotName);
    int figId = _plotName2ID.at(plotName) + 1;

    plt::figure(figId);

    if(_inited3D.count(plotName) == 0){
        plt::clf();                       // 首次：清 figure，plot3 内部自动建 3D 轴
        _inited3D.insert(plotName);
    }else{
        plt::cla();                       // 后续：只清当前 3D 轴内容，保留 axes，plot3 复用
    }

    for(int i(0); i < plot->curveCount; ++i){
        plt::plot3(plot->curves[i]->x, plot->curves[i]->y, plot->curves[i]->z,
                   {{"label", plot->labels[i]}});
    }
    plt::title(plot->plotName);           // 放到 plot3 之后，首次 add_subplot 换 axes 也不丢
    plt::xlabel("X");
    plt::ylabel("Y");
    plt::set_zlabel("Z");
    plt::legend();
    plt::grid(true);
}

inline void PyPlot::showPlot3D(const std::vector<std::string>& plotNameVec){
    for(const auto& name : plotNameVec){
        showPlot3D(name);
    }
}

// ============ 2D 加帧 ============
inline void PyPlot::addFrame(const std::string& plotName, double value){
    _checkStart();
    Plot* plot = _getPlotPtr(plotName);
    addFrame(plotName, plot->getX(startT), value);
}
inline void PyPlot::addFrame(const std::string& plotName, double x, double value){
    std::lock_guard<std::mutex> lk(_mtx);
    Plot* plot = _getPlotPtr(plotName);
    plot->curves[0]->x.push_back(x);
    plot->curves[0]->y.push_back(value);
}
template <typename T>
inline void PyPlot::addFrame(const std::string& plotName, T* valueArray){
    _checkStart();
    Plot* plot = _getPlotPtr(plotName);
    addFrame(plotName, plot->getX(startT), valueArray);
}
template <typename T>
inline void PyPlot::addFrame(const std::string& plotName, double x, T* valueArray){
    std::lock_guard<std::mutex> lk(_mtx);
    Plot* plot = _getPlotPtr(plotName);
    for(int i(0); i < plot->curveCount; ++i){
        plot->curves[i]->x.push_back(x);
        plot->curves[i]->y.push_back(valueArray[i]);
    }
}
template <typename T>
inline void PyPlot::addFrame(const std::string& plotName, const Eigen::MatrixBase<T>& vec){
    _checkStart();
    Plot* plot = _getPlotPtr(plotName);
    addFrame(plotName, plot->getX(startT), vec);
}
template <typename T>
inline void PyPlot::addFrame(const std::string& plotName, double x, const Eigen::MatrixBase<T>& vec){
    std::lock_guard<std::mutex> lk(_mtx);
    Plot* plot = _getPlotPtr(plotName);
    for(int i(0); i < plot->curveCount; ++i){
        plot->curves[i]->x.push_back(x);
        plot->curves[i]->y.push_back(vec(i));
    }
}
template <typename T>
inline void PyPlot::addFrame(const std::string& plotName, const std::vector<T>& vec){
    _checkStart();
    Plot* plot = _getPlotPtr(plotName);
    addFrame(plotName, plot->getX(startT), vec);
}
template <typename T>
inline void PyPlot::addFrame(const std::string& plotName, double x, const std::vector<T>& vec){
    std::lock_guard<std::mutex> lk(_mtx);
    Plot* plot = _getPlotPtr(plotName);
    for(int i(0); i < plot->curveCount; ++i){
        plot->curves[i]->x.push_back(x);
        plot->curves[i]->y.push_back(vec[i]);
    }
}
template <typename T>
inline void PyPlot::addFrame(const std::string& plotName,
                             const Eigen::MatrixBase<T>& xVec,
                             const Eigen::MatrixBase<T>& yVec){
    std::lock_guard<std::mutex> lk(_mtx);
    Plot* plot = _getPlotPtr(plotName);
    assert(plot->curveCount <= xVec.size() && plot->curveCount <= yVec.size());
    for(int i(0); i < plot->curveCount; ++i){
        plot->curves[i]->x.push_back(xVec(i));
        plot->curves[i]->y.push_back(yVec(i));
    }
}

// ============ 3D 加帧 ============
inline void PyPlot::addFrame3D(const std::string& plotName, double x, double y, double z){
    std::lock_guard<std::mutex> lk(_mtx);
    Plot* plot = _getPlotPtr(plotName);
    plot->curves[0]->x.push_back(x);
    plot->curves[0]->y.push_back(y);
    plot->curves[0]->z.push_back(z);
}
template <typename T>
inline void PyPlot::addFrame3D(const std::string& plotName,
                               const Eigen::MatrixBase<T>& xVec,
                               const Eigen::MatrixBase<T>& yVec,
                               const Eigen::MatrixBase<T>& zVec){
    std::lock_guard<std::mutex> lk(_mtx);
    Plot* plot = _getPlotPtr(plotName);
    assert(plot->curveCount <= xVec.size() &&
           plot->curveCount <= yVec.size() &&
           plot->curveCount <= zVec.size());
    for(int i(0); i < plot->curveCount; ++i){
        plot->curves[i]->x.push_back(xVec(i));
        plot->curves[i]->y.push_back(yVec(i));
        plot->curves[i]->z.push_back(zVec(i));
    }
}

#endif // PYPLOT_H










// #ifndef PYPLOT_H
// #define PYPLOT_H

// #include <map>
// #include <thread>
// #include <vector>
// #include <string>
// #include <eigen3/Eigen/Dense>
// #include <iostream>
// #include "thirdParty/matplotlibcpp.h"
// #include "common/timeMarker.h"
// #include <set>

// namespace plt = matplotlibcpp;

// struct Curve{
//     std::vector<double> x;      // 横轴
//     std::vector<double> y;      // 纵轴
//     std::vector<double> z;      // 3D 用；2D 时为空

//     // 打印某 x 阈值之后连续 pointNum 个点（调试时用于在打印里定位时间点附近的数据）
//     // void printXY(double xRough, int pointNum){
// //         for(int i(0); i<x.size(); ++i){
// //             if(xRough < x[i]){
// //                 for(int j(0); j < pointNum; ++j){
// //                     std::cout << "  X: " << x[i+j] << ", Y: " << y[i+j] << std::endl;
// //                 }
// //                 break;
// //             }
// //         }
//     // }
// };

// struct Plot{
//     std::vector<Curve*> curves;             // 曲线指针数组
//     std::vector<std::string> labels;        // 图例文字
//     std::string plotName;
//     int curveCount;
//     bool is3D = false;          // 默认 2D

//     std::map<std::string, int> curveName2ID;    // 曲线名 → 索引

//     Plot(std::string name, int count, std::vector<std::string> labelVec, bool is3d = false)
//         :plotName(name), curveCount(count), labels(labelVec), is3D(is3d){
//         for(int i(0); i < count; ++i){
//             curveName2ID.insert(std::pair<std::string, int>(labels[i], i));
//             curves.push_back(new Curve());
//         }
//     }

//     ~Plot(){
//         for(int i(0); i < curveCount; ++i){
//             delete curves[i];
//         }
//     }

//     // 当前时刻（相对 startT 的秒数）
//     double getX(long long startT){
//         return (double)(getSystemTime() - startT) * 1e-6;
//     }

// //     void printXY(std::string curveName, double xRough, int pointNum){
// //         std::cout << "[DEBUG] Plot: " << plotName << ", Curve: " << curveName << std::endl;
// //         curves[curveName2ID[curveName]]->printXY(xRough, pointNum);
// //     }
// };

// class PyPlot{
// public:
//     PyPlot();
//     ~PyPlot();
//     void DePlot();

//     // 2D 建图
//     void addPlot(std::string plotName, int curveCount, std::vector<std::string> labelVec);
//     void addPlot(std::string plotName, int curveCount);

//     // 3D 建图
//     void addPlot3D(const std::string& plotName, int curveCount, const std::vector<std::string>& labelVec);
//     void addPlot3D(const std::string& plotName, int curveCount);

//     // 2D 显示
//     void showPlot(std::string plotName);                    // 单图
//     void showPlot(const std::vector<std::string>& plotNameVec);    // 多图（不退出程序）
//     void showPlotAll();                                     // 全部显示后 exit(0) 结束进程

//     // 3D 显示
//     void showPlot3D(const std::string& plotName);
//     void showPlot3D(const std::vector<std::string>& plotNameVec);

//     // 打印某 x 阈值附近点
// //     void printXY(std::string plotName, std::string curveName, double xRough, int pointNum = 1);

//     // 添加一帧数据（以当前时间作为 x）
//     void addFrame(std::string plotName, double value);
//     void addFrame(std::string plotName, double x, double value);

//     // 模板重载：指针、Eigen 向量/矩阵、std::vector
//     template <typename T>
//     void addFrame(std::string plotName, T* valueArray);
//     template <typename T>
//     void addFrame(std::string plotName, double x, T* valueArray);

//     template <typename T>
//     void addFrame(std::string plotName, const Eigen::MatrixBase<T> &vec);
//     template <typename T>
//     void addFrame(std::string plotName, double x, const Eigen::MatrixBase<T> &vec);

//     template <typename T>
//     void addFrame(std::string plotName, const std::vector<T> &vec);
//     template <typename T>
//     void addFrame(std::string plotName, double x, const std::vector<T> &vec);

//     //自主设计
//     template <typename T>
//     void addFrame(std::string plotName, const Eigen::MatrixBase<T>& xVec,  const Eigen::MatrixBase<T>& yVec);

//     // 3D 加帧
//     // 单条曲线一个 (x,y,z) 点
//     void addFrame3D(const std::string& plotName, double x, double y, double z);
//     // 多条曲线，每条一个点：xVec/yVec/zVec 长度 = curveCount
//     template <typename T>
//     void addFrame3D(const std::string& plotName,
//                     const Eigen::MatrixBase<T>& xVec,
//                     const Eigen::MatrixBase<T>& yVec,
//                     const Eigen::MatrixBase<T>& zVec);

// private:
//     void _checkStart();                             // 懒初始化 startT
//     int _plotCount = 0;                             // 图的数量
//     std::map<std::string, int> _plotName2ID;        // 图名 → 索引
//     std::vector< Plot* > _plots;                    // 索引 → Plot* 对象
// //     long long _pointNum;
//     // Plot* _getPlotPtr(std::string plotName);
//     Plot* _getPlotPtr(const std::string& plotName);
//     bool start;
//     long long startT;                               //微秒级
//     std::set<std::string> _inited3D;
// };

// inline PyPlot::PyPlot(){
//     start = false;
// }

// // inline PyPlot::~PyPlot(){
// //     for(int i(0); i < _plotCount; ++i){
// //         delete _plots[i];
// //         _plots.clear();
// //     }
// // }
// inline PyPlot::~PyPlot(){
//     for(auto* p : _plots) delete p;
//     _plots.clear();
// }

// inline void PyPlot::DePlot(){
//     for(auto* p : _plots) delete p;
//     _plots.clear();
//     _plotName2ID.clear();
//     _plotCount = 0;
//     _inited3D.clear();        // ← 清掉已建轴记录
//     start = false;              // 允许重新计时
// }

// inline void PyPlot::_checkStart(){
//     if(!start){
//         start = true;
//         startT = getSystemTime();   //微秒级
//     }
// }

// // inline Plot* PyPlot::_getPlotPtr(std::string plotName){
// //     if(_plotName2ID.count(plotName) == 0){
// //         std::cout << "[ERROR] Plot " << plotName << " does not exist" << std::endl;
// //         exit(-1);
// //     }else{
// //         return _plots[_plotName2ID[plotName]];
// //     }
// // }
// inline Plot* PyPlot::_getPlotPtr(const std::string& plotName){
//     auto it = _plotName2ID.find(plotName);
//     if(it == _plotName2ID.end()){
//         std::cout << "[ERROR] Plot " << plotName << " does not exist" << std::endl;
//         exit(-1);
//     }
//     return _plots[it->second];
// }
// // // 打印某 x 阈值附近点
// // inline void PyPlot::printXY(std::string plotName, std::string curveName, double xRough, int pointNum){
// //     _plots[_plotName2ID[plotName]]->printXY(curveName, xRough, pointNum);
// // }

// // 2D建图（先建后用）
// inline void PyPlot::addPlot(std::string plotName, int curveCount, std::vector<std::string> labelVec){
//     if(_plotName2ID.count(plotName) == 0){
//         _plotName2ID.insert(std::pair<std::string, int>(plotName, _plotCount));
//         ++_plotCount;

//         _plots.push_back( new Plot(plotName, curveCount, labelVec, false) );
//     }else{
//         std::cout << "[ERROR] Already has same Plot: " << plotName << std::endl;
//         exit(-1);
//     }
// }

// inline void PyPlot::addPlot(std::string plotName, int curveCount){
//     std::vector<std::string> label;
//     for(int i(0); i < curveCount; ++i){
//         label.push_back(std::to_string(i+1));
//     }
//     addPlot(plotName, curveCount, label);
// }

// // 3D建图（先建后用）
// inline void PyPlot::addPlot3D(const std::string& plotName, int curveCount,
//                               const std::vector<std::string>& labelVec){
//     if((int)labelVec.size() != curveCount){
//         std::cout << "[ERROR] labelVec size mismatch for " << plotName << std::endl;
//         exit(-1);
//     }
//     if(_plotName2ID.count(plotName) == 0){
//         _plotName2ID.insert({plotName, _plotCount});
//         ++_plotCount;
//         _plots.push_back(new Plot(plotName, curveCount, labelVec, true));
//     }else{
//         std::cout << "[ERROR] Already has same Plot: " << plotName << std::endl;
//         exit(-1);
//     }
// }

// inline void PyPlot::addPlot3D(const std::string& plotName, int curveCount){
//     std::vector<std::string> label;
//     for(int i(0); i < curveCount; ++i) label.push_back(std::to_string(i+1));
//     addPlot3D(plotName, curveCount, label);
// }

// // 显示
// inline void PyPlot::showPlot(std::string plotName){
//     Plot* plot = _getPlotPtr(plotName);
//     int figId = _plotName2ID[plotName] + 1;
//     plt::figure(figId);
//     plt::clf();  // 清除上一帧
//     plt::title(plot->plotName);                 // 标题
//     for(int i(0); i < plot->curveCount; ++i){
//         plt::named_plot(plot->labels[i], plot->curves[i]->x, plot->curves[i]->y);
//     }
//     plt::legend();
//     plt::grid(true);
//     // plt::show();                                // 阻塞显示
// }

// // inline void PyPlot::showPlot(std::vector<std::string> plotNameVec){
// //     for(std::vector<std::string>::iterator itName = plotNameVec.begin(); itName != plotNameVec.end(); ++itName){
// //         int figId = _plotName2ID.at(name) + 1;
// //         plt::figure(figId);
// //         plt::clf();
// //         plt::title(plot->plotName);
// //         plt::figure( );  
// //         plt::clf();  // 清除上一帧
// //         Plot* plot = _plots[_plotName2ID[*itName]];
// //         plt::title(plot->plotName);
// //         for(int i(0); i < plot->curveCount; ++i){
// //             plt::named_plot(plot->labels[i], plot->curves[i]->x, plot->curves[i]->y);
// //         }
// //         plt::legend();
// //     }
// // //     plt::show();
// // }
// inline void PyPlot::showPlot(const std::vector<std::string>& plotNameVec){
//     for(const auto& name : plotNameVec){
//         Plot* plot = _getPlotPtr(name);
//         int figId = _plotName2ID.at(name) + 1;
//         plt::figure(figId);
//         plt::clf();
//         plt::title(plot->plotName);
//         for(int i(0); i < plot->curveCount; ++i){
//             plt::named_plot(plot->labels[i], plot->curves[i]->x, plot->curves[i]->y);
//         }
//         plt::legend();
//         plt::grid(true);
//     }
// }

// inline void PyPlot::showPlotAll(){
//     for(int i(0); i < _plotCount; ++i){
//         Plot* plot = _plots[i];
//         if(plot->is3D) continue;            // 2D 批量显示跳过 3D 图
//         int figId = i + 1;
//         plt::figure(figId);
//         plt::clf();
//         plt::title(plot->plotName);
//         for(int j(0); j < plot->curveCount; ++j)
//             plt::named_plot(plot->labels[j], plot->curves[j]->x, plot->curves[j]->y);
//         plt::legend();
//         plt::grid(true);
//     }
// }

// // ---------- 3D 显示 ----------

// inline void PyPlot::showPlot3D(const std::string& plotName){
//     Plot* plot = _getPlotPtr(plotName);
//     int figId = _plotName2ID.at(plotName) + 1;
    

//     plt::figure(figId);

//     if(_inited3D.count(plotName) == 0){
//         plt::clf();                       // 首次：清整个 figure，让 plot3 内部建 3D 轴
//         _inited3D.insert(plotName);
//     }else{
//         plt::cla();                       // 后续：只清当前 3D 轴内容，保留 axes
//     }

//     plt::title(plot->plotName);
//     for(int i(0); i < plot->curveCount; ++i){
//         plt::plot3(plot->curves[i]->x, plot->curves[i]->y, plot->curves[i]->z,
//                    {{"label", plot->labels[i]}});
//     }
//     plt::xlabel("X");
//     plt::ylabel("Y");
//     plt::set_zlabel("Z");
//     plt::legend();
//     plt::grid(true);
// }

// inline void PyPlot::showPlot3D(const std::vector<std::string>& plotNameVec){
//     for(const auto& name : plotNameVec){
//         Plot* plot = _getPlotPtr(name);
//         int figId = _plotName2ID.at(name) + 1;
//         plt::figure(figId);
//         plt::clf();
//         plt::title(plot->plotName);
//         for(int i(0); i < plot->curveCount; ++i){
//             plt::plot3(plot->curves[i]->x, plot->curves[i]->y, plot->curves[i]->z,
//                        {{"label", plot->labels[i]}});
//         }
//         plt::xlabel("X");
//         plt::ylabel("Y");
//         plt::set_zlabel("Z");
//         plt::legend();
//         plt::grid(true);
//     }
// }

// // 添加一帧数据（以当前时间作为 x）
// inline void PyPlot::addFrame(std::string plotName, double value){
//     _checkStart();
//     Plot* plot = _getPlotPtr(plotName);
//     addFrame(plotName, plot->getX(startT), value);
// }

// inline void PyPlot::addFrame(std::string plotName, double x, double value){
//     Plot* plot = _getPlotPtr(plotName);
    
//     plot->curves[0]->x.push_back(x);
//     plot->curves[0]->y.push_back(value);
// }

// template <typename T>
// inline void PyPlot::addFrame(std::string plotName, T* valueArray){
//     _checkStart();
//     Plot* plot = _getPlotPtr(plotName);
//     addFrame(plotName, plot->getX(startT), valueArray);
// }

// template <typename T>
// inline void PyPlot::addFrame(std::string plotName, double x, T* valueArray){
//     Plot* plot = _getPlotPtr(plotName);

//     for(int i(0); i < plot->curveCount; ++i){
//         plot->curves[i]->x.push_back(x);
//         plot->curves[i]->y.push_back(valueArray[i]);
//     }
// }

// template <typename T>
// inline void PyPlot::addFrame(std::string plotName, const Eigen::MatrixBase<T> &vec){
//     _checkStart();
//     Plot* plot = _getPlotPtr(plotName);
//     addFrame(plotName, plot->getX(startT), vec);
// }

// template <typename T>
// inline void PyPlot::addFrame(std::string plotName, double x, const Eigen::MatrixBase<T> &vec){
//     Plot* plot = _getPlotPtr(plotName);

//     for(int i(0); i < plot->curveCount; ++i){
//         plot->curves[i]->x.push_back(x);
//         plot->curves[i]->y.push_back(vec(i));
//     }
// }

// template <typename T>
// inline void PyPlot::addFrame(std::string plotName, const std::vector<T> &vec){
//     _checkStart();
//     Plot* plot = _getPlotPtr(plotName);
//     addFrame(plotName, plot->getX(startT), vec);
// }

// template <typename T>
// inline void PyPlot::addFrame(std::string plotName, double x, const std::vector<T> &vec){
//     Plot* plot = _getPlotPtr(plotName);

//     for(int i(0); i < plot->curveCount; ++i){
//         plot->curves[i]->x.push_back(x);
//         plot->curves[i]->y.push_back(vec[i]);
//     }
// }

// template <typename T>
// inline void PyPlot::addFrame(std::string plotName, const Eigen::MatrixBase<T>& xVec, const Eigen::MatrixBase<T>& yVec){
//     Plot* plot = _getPlotPtr(plotName);
//     assert(plot->curveCount <= xVec.size() && plot->curveCount <= yVec.size());
//     for(int i(0); i < plot->curveCount; ++i){
//         plot->curves[i]->x.push_back(xVec(i));
//         plot->curves[i]->y.push_back(yVec(i));
//     }
// }

// // ---------- 3D 加帧 ----------
// inline void PyPlot::addFrame3D(const std::string& plotName, double x, double y, double z){
//     Plot* plot = _getPlotPtr(plotName);
//     plot->curves[0]->x.push_back(x);
//     plot->curves[0]->y.push_back(y);
//     plot->curves[0]->z.push_back(z);
// }
// template <typename T>
// inline void PyPlot::addFrame3D(const std::string& plotName,
//                                const Eigen::MatrixBase<T>& xVec,
//                                const Eigen::MatrixBase<T>& yVec,
//                                const Eigen::MatrixBase<T>& zVec){
//     Plot* plot = _getPlotPtr(plotName);
//     assert(plot->curveCount <= xVec.size() &&
//            plot->curveCount <= yVec.size() &&
//            plot->curveCount <= zVec.size());
//     for(int i(0); i < plot->curveCount; ++i){
//         plot->curves[i]->x.push_back(xVec(i));
//         plot->curves[i]->y.push_back(yVec(i));
//         plot->curves[i]->z.push_back(zVec(i));
//     }
// }

// #endif // PYPLOT_H