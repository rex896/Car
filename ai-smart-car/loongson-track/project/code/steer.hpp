#pragma once

#include "track.hpp"

// 无独立线程：主循环每帧调用 update，内部写舵机 PWM。
class Steer
{
public:
    bool start();
    void stop();
    // 根据 track.error_px 算目标角并下发；丢线保持/超时回中由你实现。
    int update(const TrackResult& track);
    float turn_ratio() const; // [-1,1]，左正右负，给 drive 差速用
    int angle() const { return angle_; }

private:
    int angle_ = CAR_SERVO_CENTER;
};
