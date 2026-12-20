#pragma once

#include "track.hpp"
#include <algorithm>
#include <array>
#include <cmath>

// Crosswalk 地图的预览和舵机跟线共用参数。距离单位为 160×100 俯视图像素。
namespace ipm
{
constexpr float half_width = 14.55f; // 当前地图直道实测 W=29.1 px，单边沿法线向内偏移半宽
constexpr int target_row = 44;     // 正常前瞻行，减小看得更远
constexpr int fallback_rows = 5;   // 急弯取最近连续段的前几行，避免整段平均拉直弯道
constexpr int display_every = 4;   // 每处理几帧刷新一次 IPS
constexpr int width = 160, height = 100;
constexpr float axis = 79.5f;

struct Point
{
    float x = -1, y = -1;
    bool valid() const { return x >= 0 && x < width && y >= 0 && y < height; }
};

// 队友 generate_ground_remap.py 中 H 的正向变换。输入是未裁剪原图的坐标，
// 还原标定时的缩放与像素中心，输出右向为正、前向为负的屏幕坐标。
inline Point project(float x, float y)
{
    const float u = ((x + 0.5f) * 197 / 160 - 99.5f) / 100;
    const float v = ((y + 0.5f) * 148 / 120 - 80.5f) / 100;
    const float d = 0.024368242f * u + 1.39095565f * v + 1;
    if (d <= 0) return {};
    const float forward = (5.1341613f * u - 2.5320052f * v + 36.28461f) / d;
    const float right = (32.903625f * u + 2.853823f * v + 0.7380515f) / d;
    return {axis + right, 95.f - forward};
}

using Rows = std::array<float, height>;

inline Point select_target(const Rows& center)
{
    constexpr int min_hits = 3;
    static_assert(target_row >= 0 && target_row < height, "前瞻行必须在俯视图内");
    static_assert(fallback_rows >= min_hits, "急弯前瞻至少需要 3 行");
    float sum = 0;
    int hits = 0;
    for (int y = std::max(0, target_row - 4); y <= std::min(height - 1, target_row + 4); ++y)
    {
        if (center[y] < 0) continue;
        sum += center[y];
        ++hits;
    }
    if (hits >= min_hits) return {sum / hits, float(target_row)};

    // 急弯中线可能只在画面下方。从前瞻行往车头找，断行就重新计数。
    // 至少连续 3 行才可信，黄点画在实际取样段的中央。
    for (int y = target_row; y < height; )
    {
        if (center[y] < 0)
        {
            ++y;
            continue;
        }
        const int first = y;
        sum = 0;
        while (y < height && y - first < fallback_rows && center[y] >= 0)
        {
            sum += center[y];
            ++y;
        }
        const int count = y - first;
        if (count >= min_hits) return {sum / count, (first + y - 1) * 0.5f};
    }
    return {};
}

struct Side
{
    Rows edge, offset;
    std::vector<Point> points;
};

class Preview
{
    std::array<Point, CAR_IMG_W * CAR_IMG_H> lookup{};
    std::vector<Point> segment;

    // 按爬边方向取局部切线。左右边朝路内的法线符号相反，断点两侧独立计算。
    void finish_segment(Side& side, float sign)
    {
        const int count = static_cast<int>(segment.size());
        for (int i = 0; i < count; ++i)
        {
            const Point a = segment[std::max(0, i - 4)];
            const Point b = segment[std::min(count - 1, i + 4)];
            const float dx = b.x - a.x, dy = b.y - a.y;
            const float length = std::sqrt(dx * dx + dy * dy);
            if (length < 2.f) continue;
            const float scale = sign * half_width / length;
            const Point center{segment[i].x - dy * scale, segment[i].y + dx * scale};
            if (!center.valid()) continue;
            const int row = static_cast<int>(center.y);
            if (side.offset[row] < 0) side.offset[row] = center.x;
        }
        segment.clear();
    }

    void trace(const std::vector<EdgePoint>& contour, Side& side, float sign)
    {
        side.edge.fill(-1);
        side.offset.fill(-1);
        side.points.clear();
        for (const auto& point : contour)
        {
            const Point p = lookup[point.y * CAR_IMG_W + point.x];
            if (point.segment_start || !p.valid()) finish_segment(side, sign);
            if (!p.valid()) continue;
            const int row = static_cast<int>(p.y);
            if (side.edge[row] < 0) side.edge[row] = p.x;
            side.points.push_back(p);
            // 近端投影点很密，间距接近一个像素再用于估计方向。
            if (!segment.empty())
            {
                const float dx = p.x - segment.back().x, dy = p.y - segment.back().y;
                if (dx * dx + dy * dy < 0.81f) continue;
            }
            segment.push_back(p);
        }
        finish_segment(side, sign);
    }

public:
    Side left, right;
    Rows center;
    Point target;
    float measured_width = 0;

    Preview()
    {
        static_assert(CAR_IMG_W == 160 && CAR_IMG_H == 120, "映射表要求 160×120 原图");
        // 与 V1 使用相同的有效裁剪区，区外点保持无效。
        for (int y = 17; y <= 102; ++y)
            for (int x = 2; x <= 157; ++x)
                lookup[y * CAR_IMG_W + x] = project(x, y);
    }

    void update(const TrackContours& contours)
    {
        trace(contours.left, left, 1);
        trace(contours.right, right, -1);
        center.fill(-1);
        Rows widths{};
        int samples = 0;
        for (int y = 0; y < height; ++y)
        {
            const float l = left.edge[y], r = right.edge[y];
            const float a = left.offset[y], b = right.offset[y];
            if (l >= 0 && r > l)
            {
                if (y >= 20 && y <= 60) widths[samples++] = r - l;
                center[y] = (l + r) * 0.5f;
            }
            else if (a >= 0 && b >= 0) center[y] = (a + b) * 0.5f;
            else center[y] = std::max(a, b);
        }
        // W 仅供在直道上核对全宽，弯道和斑马线测值不写回参数。
        std::sort(widths.begin(), widths.begin() + samples);
        measured_width = samples >= 5 ? widths[samples / 2] : 0;
        target = select_target(center);
    }
};
}
