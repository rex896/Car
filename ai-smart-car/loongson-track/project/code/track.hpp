#pragma once

#include <cstdint>

#include "car_config.h"

// 每一行的搜边结果。没有边时保持 -1。
struct TrackRow
{
    int left = -1;
    int right = -1;
    int center = -1;
};

struct TrackResult
{
    int valid_rows = 0;
    int single_rows = 0;
    int learned_rows = 0;
    float error_px = 0.0f; // 正：赛道中心偏右
    bool valid = false;
};

// gray/binary：宽*高；rows 至少 CAR_IMG_H 个。
// widths 跨帧保留：直道学宽后，单边用 learned 做半宽补中线。
struct TrackWidth
{
    int learned = 0;        // >0 表示本行赛宽已冻结（像素）
    int candidate = 0;      // 正在观察的宽度
    int stable_frames = 0;  // 连续稳定帧数
};

// allow_learn：true 时才在直道上更新学宽（由 KEY1 按住打开）
TrackResult find_track(const std::uint8_t* gray, std::uint8_t* binary,
                       int width, int height, TrackRow* rows, TrackWidth* widths,
                       const std::uint8_t* roadside = nullptr,
                       bool allow_learn = false);
