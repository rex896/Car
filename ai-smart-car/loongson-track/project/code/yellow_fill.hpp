#pragma once

#include <cstdint>

#include <opencv2/opencv.hpp>

#include "car_config.h"

/*
 * ========== 模块：yellow_fill（黄框按蓝底处理）==========
 * 二值化前把黄像素灰度改成邻近蓝底亮度，避免黄边被当成赛道边。
 * CAR_YELLOW_FILL=0 时 process 只做缩放灰度，行为与关掉模块一样。
 * 屏显用 preview_gray（原灰）；搜边用 track_gray（可能已填黄）。
 */
class YellowFill
{
public:
    // frame：摄像头 BGR 或灰图
    // preview_gray / track_gray / roadside：输出，尺寸 out_w x out_h
    // roadside：0/255，黄填过的位置也会标成“背景”；蓝不够时为空 Mat
    // 返回：本帧是否做了黄填充
    bool process(const cv::Mat& frame,
                 cv::Mat& preview_gray,
                 cv::Mat& track_gray,
                 cv::Mat& roadside,
                 int out_w, int out_h);

private:
    // 单行：黄带用两侧蓝灰插值填掉，并写入 roadside
    static void fill_yellow_row(std::uint8_t* gray, std::uint8_t* roadside,
                                const std::uint8_t* yellow,
                                const std::uint8_t* blue_samples,
                                int width, int fallback);

    cv::Mat bgr_;            // 缩到工作尺寸的彩图
    cv::Mat hsv_;
    cv::Mat blue_mask_;      // 宽松蓝（背景）
    cv::Mat blue_samples_;   // 饱和度更高的蓝（取亮度）
    cv::Mat yellow_mask_;
    cv::Mat track_buffer_;   // 填黄后的灰度，避免改 preview
};
