#include "speed_pid.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace
{
// 误差用每约 10 ms 的编码器计数，输出用千分制占空比。
constexpr float kp = 0.2f; // 比例增益，处理相邻周期的误差变化。
constexpr float ki = 0.02f; // 积分增益，逐周期补偿持续误差。
constexpr float speed_filter_ms = 30.0f; // 编码器速度平滑时间常数，毫秒。
}

void SpeedPid::reset()
{
    previous_error_ = 0;
    duty_ = 0.0f;
}

int SpeedPid::update(int target, int measured, int limit)
{
    // 增量式 PI：在上次实际输出上加本周期的修正。
    const int error = target - measured;
    duty_ = std::clamp(duty_ + kp * (error - previous_error_) + ki * error,
                       0.0f, static_cast<float>(limit));
    previous_error_ = error;
    return output();
}

int SpeedPid::output() const
{
    return static_cast<int>(std::lround(duty_));
}

float smooth_encoder_count(float previous, int pulse_count, float elapsed_ms)
{
    // 按实际时间折算为每 10 ms 计数，并用同一时间间隔更新平滑值。
    return (previous * speed_filter_ms + 10.0f * pulse_count) / (speed_filter_ms + elapsed_ms);
}

int encoder_delta(unsigned short previous, unsigned short current, int direction)
{
    const int wrapped = static_cast<std::uint16_t>(current - previous);
    const int count = wrapped < 32768 ? wrapped : wrapped - 65536;
    return direction * count;
}
