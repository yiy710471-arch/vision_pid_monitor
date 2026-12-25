#ifndef LOWPASS_H
#define LOWPASS_H

/*
 * 一阶低通滤波器，用于平滑 PID 的横向误差输入。
 *
 *   y[n] = alpha * y[n-1] + (1 - alpha) * x[n]
 *
 * alpha 越接近 1 越平滑，但相位滞后越大；alpha = 0 等价于不滤波。
 * 首帧（或 reset() 之后）直接用输入值初始化，避免从 0 起步制造虚假大跳变。
 */
struct LowPassFilter {
    double alpha; /* 平滑系数，取值 [0, 1) */
    double value; /* 当前滤波输出 */
    bool primed;  /* 是否已用首帧完成初始化 */

    explicit LowPassFilter(double a = 0.7) : alpha(a), value(0.0), primed(false) {}

    void reset()
    {
        value = 0.0;
        primed = false;
    }

    double update(double x)
    {
        if (!primed) {
            value = x;
            primed = true;
        } else {
            value = alpha * value + (1.0 - alpha) * x;
        }
        return value;
    }
};

#endif  // LOWPASS_H
