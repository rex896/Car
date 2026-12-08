#pragma once

class Steer;

// 无独立线程：主循环调用 update。KEY2 / 开环 / 闭环都在这里做。
class Drive
{
public:
    bool start(int speed_target = 0, int reverse_inner = 0);
    void stop();
    // frame_ok：本周期有有效处理帧；turn_ratio 来自 Steer。
    void update(bool frame_ok, float turn_ratio);
    bool moving() const { return moving_; }

private:
    int speed_target_ = 0;
    int reverse_inner_ = 0;
    bool moving_ = false;
};
