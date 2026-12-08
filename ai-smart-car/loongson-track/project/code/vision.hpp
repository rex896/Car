#pragma once

#include <cstdint>

#include <opencv2/opencv.hpp>

#include "track.hpp"

/*
 * ========== 模块：vision（图像处理）==========
 * 负责：转灰、二值化、灰度预览、画边线
 * 不负责：搜边算法（那是 track.cpp）
 */

// 灰度 0~255 → 屏幕用的 RGB565
std::uint16_t vision_gray_to_rgb565(std::uint8_t gray);

// frame → gray(out_w x out_h) + binary(0/1)（无黄处理时的一站式接口）
void vision_make_binary(const cv::Mat& frame, cv::Mat& gray, cv::Mat& binary,
                        int out_w, int out_h);

// 已有灰度 → 模糊 + 自适应阈值 → binary(0/1)；给 yellow_fill 之后用
void vision_binarize(cv::Mat& gray, cv::Mat& binary);

// 把灰度图填进 RGB565 预览缓冲
void vision_fill_gray_preview(const std::uint8_t* gray, std::uint16_t* preview,
                              int width, int height);

// 在预览上画：左红、右青、中绿
void vision_draw_track(std::uint16_t* preview, int width, int height,
                       const TrackRow* rows);