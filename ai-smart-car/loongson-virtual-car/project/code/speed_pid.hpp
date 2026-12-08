#pragma once

// 左右轮分别保存一份增量 PI 状态，每约 10 ms 更新一次。
class SpeedPid
{
public:
    void reset();
    int update(int target, int measured, int limit);
    int output() const;

private:
    int previous_error_ = 0;
    float duty_ = 0.0f;
};

// 正交计数器为 16 位，跨越零点时按计数器回绕计算增量。
int encoder_delta(unsigned short previous, unsigned short current, int direction);

// 将本次增量按实际采样间隔折算为每 10 ms 的平滑计数。
float smooth_encoder_count(float previous, int pulse_count, float elapsed_ms);
