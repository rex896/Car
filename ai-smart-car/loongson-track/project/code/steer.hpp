#pragma once

#include <chrono>  // 用 steady_clock 记“上次有效线”的时间

#include "car_config.h"
#include "track.hpp"

/*
 * ========== 模块：Steer（阶段3 舵机跟线）==========
 * 无独立线程：主循环每帧调用 update，内部直接写舵机 PWM。
 * 用法：先在板上用 servo_test.sh --follow 配好 50Hz，再跑本程序。
 */
class Steer
{
public:
    Steer() = default;   // 默认构造：角度先放中位
    ~Steer();            // 析构时回中并关文件

    // 检查锁文件 + PWM 参数，打开 duty_cycle，写中位。成功才算启用。
    bool start();
    // 回中、关文件；之后 update 不再写硬件。
    void stop();
    // 根据 track.error_px 算目标角并下发；丢线保持，超时回中。
    int update(const TrackResult& track);
    void hold_angle(int angle);  // 斑马线、IN 或 R1 指定舵角，清除 D 项历史
    // [-1,1]：左正右负，以后给电机差速用。
    float turn_ratio() const;
    // 当前下发的舵机指令角（约 78～98，中位 88）。
    int angle() const { return angle_; }
    // start 成功过且还没 stop。
    bool active() const { return duty_fd_ >= 0; }

private:
    // 把 angle 换成脉宽纳秒，写入 /duty_cycle。
    bool write_angle(int angle);
    // 读 sysfs 里某一个控制文件（period / enable / polarity）。
    static bool pwm_ok();

    int duty_fd_ = -1;                              // duty_cycle 文件描述符，-1=未开
    int angle_ = CAR_SERVO_CENTER;                  // 当前舵角
    float previous_error_px_ = 0.0f;                // 上一有效帧的 error，给 D 项用
    bool have_previous_error_ = false;              // 是否已有上一误差（首帧不算 D）
    // 上次“有效找到线”的时刻；丢线太久就回中
    std::chrono::steady_clock::time_point last_valid_{};
};
