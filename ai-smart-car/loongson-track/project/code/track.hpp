#pragma once

#include <cstdint>
#include <vector>

#include "car_config.h"

// 按八邻域行走顺序存白道内沿。同一行可以有多个点，断开重找时标记新段。
struct EdgePoint
{
    int x;
    int y;
    bool segment_start;
};

struct TrackContours
{
    std::vector<EdgePoint> left;
    std::vector<EdgePoint> right;
};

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

// allow_learn：true 时在直道上更新学宽（预览里开机默认 true）
TrackResult find_track(const std::uint8_t* gray, std::uint8_t* binary,
                       int width, int height, TrackRow* rows, TrackWidth* widths,
                       const std::uint8_t* roadside = nullptr,
                       bool allow_learn = true, TrackContours* contours = nullptr);
