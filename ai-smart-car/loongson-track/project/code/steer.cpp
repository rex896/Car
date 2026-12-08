#include "steer.hpp"

#include <cstdio>

bool Steer::start()
{
    // TODO(你写-阶段3)：打开舵机 PWM（建议沿用 servo_test.sh 的 50Hz + 锁文件）
    // 对照：loongson-virtual-car/project/code/servo_follow.cpp
    std::fputs("Steer::start 尚未实现。\n", stderr);
    return false;
}

void Steer::stop()
{
    // TODO：回中并关闭输出
}

int Steer::update(const TrackResult& track)
{
    // TODO：P(+D)：angle = center - error_px * CAR_ANGLE_PER_PIXEL，再限幅
    (void)track;
    return angle_;
}

float Steer::turn_ratio() const
{
    return static_cast<float>(angle_ - CAR_SERVO_CENTER) / CAR_SERVO_MAX_ANGLE;
}
