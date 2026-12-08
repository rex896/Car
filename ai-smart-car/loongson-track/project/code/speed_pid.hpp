#pragma once

/*
 * ========== 模块：SpeedPid（速度环小工具）==========
 * 左右轮各一份。输入：目标/实测（约每 10ms 的编码器计数）
 * 输出：千分制占空比 0～limit（例如 40% → 400）
 */

class SpeedPid
{
public:
    void reset();                                      // 清积分，停车时用
    int update(int target, int measured, int limit);   // 算本周期占空比
    int output() const;                                // 当前占空比（千分制）

private:
    int previous_error_ = 0;  // 上一周期误差，增量式 PI 要用
    float duty_ = 0.0f;       // 当前输出（浮点，再四舍五入）
};

// 16 位正交计数器差分；direction=+1/-1 把“前进”统一成正数
int encoder_delta(unsigned short previous, unsigned short current, int direction);

// 把本次脉冲按真实间隔折算成“每 10ms 计数”，并做一点平滑
float smooth_encoder_count(float previous, int pulse_count, float elapsed_ms);
