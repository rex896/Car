#include "yellow_fill.hpp"

#include <algorithm>
#include <cmath>

/*
 * yellow_fill.cpp —— 移植旧车黄框处理（先缩到 160x120 再 HSV，省 CPU）
 * 关：CAR_YELLOW_FILL 0
 */

namespace
{
// 低半幅至少这么多蓝像素才启用（旧车：宽*高/100）
int min_blue_pixels(int out_w, int out_h)
{
    return out_w * out_h / 100;
}
}

void YellowFill::fill_yellow_row(std::uint8_t* gray, std::uint8_t* roadside,
                                 const std::uint8_t* yellow,
                                 const std::uint8_t* blue_samples,
                                 int width, int fallback)
{
    constexpr int sample_radius = 8;  // 黄带左右各搜多远找蓝

    for (int x = 0; x < width;)
    {
        if (yellow[x] == 0)
        {
            ++x;
            continue;
        }

        // 一段连续黄：[first, last]
        const int first = x;
        while (x < width && yellow[x] != 0)
        {
            ++x;
        }
        const int last = x - 1;

        // 左侧最近蓝
        int left = first - 1;
        const int left_limit = std::max(0, first - sample_radius);
        while (left >= left_limit && blue_samples[left] == 0)
        {
            --left;
        }
        // 右侧最近蓝
        int right = last + 1;
        const int right_limit = std::min(width - 1, last + sample_radius);
        while (right <= right_limit && blue_samples[right] == 0)
        {
            ++right;
        }

        const bool have_left = left >= left_limit;
        const bool have_right = right <= right_limit;

        // 紧挨真蓝时多盖 1 列混色边（旧车逻辑）
        const int begin =
            have_left && first - left > 1 && first - left <= 3 ? first - 1 : first;
        const int end =
            have_right && right - last > 1 && right - last <= 3 ? last + 1 : last;

        const int left_gray = have_left ? gray[left]
                              : have_right ? gray[right]
                                           : fallback;
        const int right_gray = have_right ? gray[right] : left_gray;

        for (int col = begin; col <= end; ++col)
        {
            int value = left_gray;
            if (have_left && have_right)
            {
                const int span = right - left;
                value = (left_gray * (right - col) + right_gray * (col - left) + span / 2) / span;
            }
            gray[col] = static_cast<std::uint8_t>(value);
            roadside[col] = 255;  // 填过的也算背景
        }
    }
}

bool YellowFill::process(const cv::Mat& frame,
                         cv::Mat& preview_gray,
                         cv::Mat& track_gray,
                         cv::Mat& roadside,
                         int out_w, int out_h)
{
    // ----- 1) 工作尺寸灰度 → 屏显用 -----
    if (frame.channels() == 1)
    {
        if (frame.cols != out_w || frame.rows != out_h)
        {
            cv::resize(frame, preview_gray, cv::Size(out_w, out_h), 0, 0, cv::INTER_AREA);
        }
        else
        {
            preview_gray = frame;
        }
    }
    else
    {
        cv::Mat gray_full;
        cv::cvtColor(frame, gray_full, cv::COLOR_BGR2GRAY);
        if (gray_full.cols != out_w || gray_full.rows != out_h)
        {
            cv::resize(gray_full, preview_gray, cv::Size(out_w, out_h), 0, 0, cv::INTER_AREA);
        }
        else
        {
            preview_gray = gray_full;
        }
    }

#if !CAR_YELLOW_FILL
    // 搜边用副本，后面 vision_binarize 会模糊，不能动 preview
    preview_gray.copyTo(track_buffer_);
    track_gray = track_buffer_;
    roadside.release();
    return false;
#else
    // 灰度图无法判黄，直接当关闭
    if (frame.channels() != 3)
    {
        preview_gray.copyTo(track_buffer_);
        track_gray = track_buffer_;
        roadside.release();
        return false;
    }

    // ----- 2) 先缩 BGR，再 HSV（比旧车“全分辨 inRange 再缩”更轻）-----
    if (frame.cols != out_w || frame.rows != out_h)
    {
        cv::resize(frame, bgr_, cv::Size(out_w, out_h), 0, 0, cv::INTER_AREA);
    }
    else
    {
        bgr_ = frame;
    }
    cv::cvtColor(bgr_, hsv_, cv::COLOR_BGR2HSV);

    // 宽松蓝：背景掩码
    cv::inRange(hsv_,
                cv::Scalar(CAR_HSV_BLUE_H_MIN, CAR_HSV_BLUE_S_MIN, CAR_HSV_BLUE_V_MIN),
                cv::Scalar(CAR_HSV_BLUE_H_MAX, 255, 255),
                blue_mask_);

    // 低半幅蓝不够 → 不填黄（避免误伤）
    const cv::Mat near_ground = blue_mask_.rowRange(out_h / 2, out_h);
    if (cv::countNonZero(near_ground) < min_blue_pixels(out_w, out_h))
    {
        preview_gray.copyTo(track_buffer_);
        track_gray = track_buffer_;
        roadside.release();
        return false;
    }

    // 黄掩码
    cv::inRange(hsv_,
                cv::Scalar(CAR_HSV_YELLOW_H_MIN, CAR_HSV_YELLOW_S_MIN, CAR_HSV_YELLOW_V_MIN),
                cv::Scalar(CAR_HSV_YELLOW_H_MAX, 255, 255),
                yellow_mask_);
    if (cv::countNonZero(yellow_mask_) == 0)
    {
        preview_gray.copyTo(track_buffer_);
        track_gray = track_buffer_;
        roadside = blue_mask_;  // 仍可把蓝底交给搜边（本版 track 暂不用）
        return false;
    }

    // 取亮度用的“更蓝”样本（S 更高，躲开偏蓝白道）
    cv::inRange(hsv_,
                cv::Scalar(CAR_HSV_BLUE_H_MIN, CAR_HSV_BLUE_SAMPLE_S_MIN, CAR_HSV_BLUE_V_MIN),
                cv::Scalar(CAR_HSV_BLUE_H_MAX, 255, 255),
                blue_samples_);
    const double blue_gray = cv::mean(preview_gray, blue_samples_)[0];
    if (blue_gray <= 0.0)
    {
        preview_gray.copyTo(track_buffer_);
        track_gray = track_buffer_;
        roadside = blue_mask_;
        return false;
    }

    // ----- 3) 在 track 副本上填黄；roadside 从蓝掩码拷出再并上黄区 -----
    preview_gray.copyTo(track_buffer_);
    blue_mask_.copyTo(roadside);
    const int fallback = cvRound(blue_gray);
    for (int y = 0; y < out_h; ++y)
    {
        fill_yellow_row(track_buffer_.ptr<std::uint8_t>(y),
                        roadside.ptr<std::uint8_t>(y),
                        yellow_mask_.ptr<std::uint8_t>(y),
                        blue_samples_.ptr<std::uint8_t>(y),
                        out_w, fallback);
    }
    track_gray = track_buffer_;
    return true;
#endif
}
