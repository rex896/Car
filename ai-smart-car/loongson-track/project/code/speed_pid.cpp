#include "speed_pid.hpp"

#include <algorithm>  // std::clamp
#include <cmath>      // std::lround
#include <cstdint>    // std::uint16_t

#include "car_config.h"

namespace
{
constexpr float speed_filter_ms = 30.0f;  // 速度平滑时间常数（毫秒）
}

/*
 * ========== reset ==========
 * 停车或启停切换时清掉积分，避免下次一脚油门顶满。
 */
void SpeedPid::reset()
{
    previous_error_ = 0;
    duty_ = 0.0f;
}

/*
 * ========== update ==========
 * 增量式 PI：
 *   error = 目标 - 实测
 *   duty += Kp*(本次误差变化) + Ki*误差
 * 再限幅到 [0, limit]。
 */
int SpeedPid::update(int target, int measured, int limit)
{
    const int error = target - measured;  // 正：还不够快，要加油
    duty_ = std::clamp(
        duty_ + CAR_SPEED_KP * static_cast<float>(error - previous_error_)
              + CAR_SPEED_KI * static_cast<float>(error),
        0.0f,
        static_cast<float>(limit));
    previous_error_ = error;  // 留给下一周期算“误差变化”
    return output();
}

int SpeedPid::output() const
{
    return static_cast<int>(std::lround(duty_));  // 浮点 → 整数千分制
}

/*
 * ========== encoder_delta ==========
 * 正交编码器是 uint16，会计数回绕（65535→0）。
 * 用无符号减法再解释成有符号短整型，得到最短增量。
 */
int encoder_delta(unsigned short previous, unsigned short current, int direction)
{
    // uint16 减法自动模 65536
    const int wrapped = static_cast<std::uint16_t>(current - previous);
    // 大于半圈当成反转回绕，折到负数
    const int count = wrapped < 32768 ? wrapped : wrapped - 65536;
    return direction * count;  // direction 把硬件符号拧成“前进为正”
}

/*
 * ========== smooth_encoder_count ==========
 * pulse_count 是这段 elapsed_ms 里的脉冲。
 * 先折成“每 10ms 多少个”，再和历史值做一阶平滑。
 */
float smooth_encoder_count(float previous, int pulse_count, float elapsed_ms)
{
    if (elapsed_ms < 1.0f)  // 间隔太短，先别除，避免炸
    {
        elapsed_ms = 1.0f;
    }
    // (旧*τ + 10ms折算值*Δt) / (τ+Δt)
    return (previous * speed_filter_ms + 10.0f * static_cast<float>(pulse_count))
         / (speed_filter_ms + elapsed_ms);
}
