#include "pedestrian.hpp"

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>

extern "C" {
#include "tinynet.h"
}

namespace
{
// 与队友的 camera_demo 一致，中心裁正方形，最近邻采样，RGB 分通道归一化。
// TinyNet 自带静态工作区，仅由独立推理线程调用。负值表示没有可靠推理结果。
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

static_assert(CAR_PERSON_CLEAR_FRAMES > 0, "无人确认次数必须大于零");
static_assert(CAR_PERSON_THRESHOLD > 0 && CAR_PERSON_THRESHOLD <= 1, "行人概率阈值超出范围");

Pedestrian::Pedestrian()
{
    if (CAR_PERSON_ENABLE) worker_ = std::thread(&Pedestrian::run, this);
}

Pedestrian::~Pedestrian()
{
    if (!worker_.joinable()) return;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping_ = true;
    }
    ready_.notify_one();
    worker_.join();
}

void Pedestrian::submit(const cv::Mat& frame)
{
    if (!CAR_PERSON_ENABLE) return;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        // 摄像头会复用原帧内存。未取走的旧图直接覆盖，避免排队。
        frame.copyTo(pending_);
        fresh_ = true;
    }
    ready_.notify_one();
}

void Pedestrian::run()
{
    int clear_count = 0;
    cv::Mat frame;
    cv::Mat gray;
    for (;;)
    {
        {
            std::unique_lock<std::mutex> lock(mutex_);
            ready_.wait(lock, [this] { return fresh_ || stopping_; });
            if (stopping_) return;
            std::swap(frame, pending_);
            fresh_ = false;
        }

        float p = -1.0f;
        if (!frame.empty() && frame.type() == CV_8UC3)
        {
            if constexpr (CAR_PERSON_GRAY)
            {
                // 仅处理推理线程的副本，复用原有裁剪、RGB 排列和归一化流程。
                cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
                cv::cvtColor(gray, frame, cv::COLOR_GRAY2BGR);
            }
            p = infer(frame.data, frame.cols, frame.rows, frame.step[0]);
        }
        // 有人或无效输入立即等待。只按新推理结果累计无人次数。
        if (p < 0 || p >= CAR_PERSON_THRESHOLD)
        {
            clear_count = 0;
            waiting_.store(true);
        }
        else if (clear_count < CAR_PERSON_CLEAR_FRAMES)
        {
            ++clear_count;
            if (clear_count == CAR_PERSON_CLEAR_FRAMES) waiting_.store(false);
        }
        probability_.store(p);
    }
}
