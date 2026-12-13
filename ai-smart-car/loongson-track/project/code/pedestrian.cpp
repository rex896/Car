#include "pedestrian.hpp"

#include <algorithm>
#include <cmath>

extern "C" {
#include "tinynet.h"
}

namespace
{
// 与队友的 camera_demo 一致，中心裁正方形，最近邻采样，RGB 分通道归一化。
// TinyNet 自带静态工作区，只在视觉线程调用。负值表示没有可靠推理结果。
float infer(const std::uint8_t* bgr, int width, int height, int stride)
{
    if (!bgr || width <= 0 || height <= 0 || stride < width * 3) return -1.0f;
    constexpr int size = TINYNET_SIZE;
    constexpr int plane = size * size;
    static float input[3 * plane];
    const int side = std::min(width, height);
    const int left = (width - side) / 2;
    const int top = (height - side) / 2;
    for (int y = 0; y < size; ++y)
    {
        const auto* row = bgr + (top + y * side / size) * stride;
        for (int x = 0; x < size; ++x)
        {
            const auto* pixel = row + (left + x * side / size) * 3;
            const int i = y * size + x;
            input[i] = pixel[2] / 127.5f - 1.0f;
            input[plane + i] = pixel[1] / 127.5f - 1.0f;
            input[2 * plane + i] = pixel[0] / 127.5f - 1.0f;
        }
    }

    float logits[2];
    if (tinynet_forward(input, logits) != 0 ||
        !std::isfinite(logits[0]) || !std::isfinite(logits[1])) return -1.0f;
    return 1.0f / (1.0f + std::exp(logits[0] - logits[1]));
}
}

Crossing Pedestrian::update(bool zebra, bool near, const std::uint8_t* bgr,
                            int width, int height, int stride)
{
    // 等待时即使行人挡住条纹也要继续推理，避免丢一次斑马线就起步。
    if (!CAR_PERSON_ENABLE || (!zebra && !waiting_))
    {
        probability_ = -1.0f;
        clear_frames_ = 0;
        return Crossing::Normal;
    }

    probability_ = infer(bgr, width, height, stride);
    if (probability_ < 0 || probability_ >= CAR_PERSON_THRESHOLD)
    {
        waiting_ = true;
        clear_frames_ = 0;
    }
    else
    {
        clear_frames_ = std::min(3, clear_frames_ + 1);
        // 远处先减速观察。条纹已到近端或此前已停车，连续三次无人再放行。
        waiting_ = (waiting_ || near) && clear_frames_ < 3;
    }
    if (waiting_) return Crossing::Wait;
    return zebra ? Crossing::Slow : Crossing::Normal;
}
