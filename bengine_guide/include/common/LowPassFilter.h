#ifndef LOWPASSFILTER
#define LOWPASSFILTER

class LPFilter{
public:
    LPFilter(double samplePeriod, double cutFrequency);         // 构造：给定采样周期(秒)与截止频率(Hz)，计算滤波系数
    ~LPFilter();
    void addValue(double newValue);         // 输入一个新样本并更新滤波值
    double getValue();                      // 获取当前滤波输出
    void clear();                           // 清除状态，下次样本重新作为初值
private:
    double _weight;                         // 新样本权重 w ∈ (0,1)
    double _pastValue;                      // 上一时刻滤波输出 y[n-1]
    bool _start;                            // 是否已经用首个样本初始化过
};

#endif  // LOWPASSFILTER