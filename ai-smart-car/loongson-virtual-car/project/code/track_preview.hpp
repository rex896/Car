#pragma once

#include <cstdint>

struct TrackRow
{
    int left = -1;
    int right = -1;
    int center = -1;
};

struct TrackWidth
{
    int learned = 0;    // 这一行在直道学到的全宽，0 表示还没标定。
    int candidate = 0;
    int stable_frames = 0;
};

struct TrackResult
{
    int valid_rows = 0;
    int single_rows = 0;
    int learned_rows = 0;
    float error_px = 0.0f;
    bool valid = false;
};

// 图像有 width * height 个像素。可选的 roadside 标出蓝色赛道外侧，widths 在帧之间保留。
TrackResult find_track(const std::uint8_t* gray, std::uint8_t* binary,
                       int width, int height, TrackRow* rows, TrackWidth* widths,
                       const std::uint8_t* roadside = nullptr);
