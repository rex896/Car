#pragma once

#include "car_config.h"
#include <cstdint>

// 斑马线限速命令由视觉线程产生，K2 仍独立决定是否允许行驶。
enum class Crossing { Normal, Slow, Wait };

class Pedestrian
{
public:
    // 输入为摄像头解码后的 BGR 原帧，stride 是每行字节数。
    Crossing update(bool zebra, bool near, const std::uint8_t* bgr,
                    int width, int height, int stride);
    float probability() const { return probability_; }

private:
    float probability_ = -1.0f;
    int clear_frames_ = 0;
    bool waiting_ = false;
};
