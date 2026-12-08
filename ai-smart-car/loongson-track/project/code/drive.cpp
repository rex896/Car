#include "drive.hpp"

#include <cstdio>

#include "car_config.h"

bool Drive::start(int speed_target, int reverse_inner)
{
    // TODO(你写-阶段4/5)：打开电机 PWM/GPIO、编码器、KEY2
    // 对照：loongson-virtual-car/project/code/motor_run.cpp、speed_pid.cpp
    speed_target_ = speed_target;
    reverse_inner_ = reverse_inner;
    std::fputs("Drive::start 尚未实现。\n", stderr);
    return false;
}

void Drive::stop()
{
    moving_ = false;
    // TODO：两路 PWM 清零，释放反向
}

void Drive::update(bool frame_ok, float turn_ratio)
{
    // TODO：KEY2 切换 moving_；超时停机；开环同占空比或闭环按 turn_ratio 分左右目标
    (void)frame_ok;
    (void)turn_ratio;
}
