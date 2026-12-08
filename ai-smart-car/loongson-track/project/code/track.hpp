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

// gray/binary：宽*高；rows 至少 CAR_IMG_H 个；widths 跨帧保留学宽状态。
// 阶段2：你实现八邻域搜边 + 近端误差。阶段6：再加学宽/单边/黄线相关逻辑。
struct TrackWidth
{
    int learned = 0;
    int candidate = 0;
    int stable_frames = 0;
};

TrackResult find_track(const std::uint8_t* gray, std::uint8_t* binary,
                       int width, int height, TrackRow* rows, TrackWidth* widths,
                       const std::uint8_t* roadside = nullptr);
