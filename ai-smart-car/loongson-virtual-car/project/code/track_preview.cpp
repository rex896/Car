#include "track_preview.hpp"

#include <algorithm>
#include <cstdlib>

namespace
{
// 搜边与赛宽参数。坐标和宽度用像素，亮度用 8 位灰度值。
constexpr int sample_width = 4;                // 比较边界左右各 4 个像素。
constexpr int min_contrast = 20 * sample_width; // 两侧平均灰度差必须大于 20。
constexpr float steering_preview_gain = 1.5f; // 近端上下两段中线差的转向增益。
constexpr int min_path_rows = 8;               // 前瞻区域至少需要 8 行有效中线。
constexpr int search_margin = 6;               // 重找时只在最近可信边线附近搜。
constexpr int frame_margin = 8;                 // 画面左右各 8 像素不作为赛道边线。
constexpr int roadside_first = 3;               // 跳过白道的窄黑描边，再看候选点外侧。
constexpr int roadside_last = 10;
constexpr int roadside_min_pixels = 3;          // 有蓝色背景时，边线外侧至少有 3 个蓝色像素。
constexpr int seed_support_rows = 2;            // 新起点要能在上方两行接续。
constexpr int max_search_gap = 6;              // 缺边后逐行放宽窗口，最多按 6 行计算。
constexpr int learning_frames = 3;              // 正对直道时连续 3 帧稳定才写入宽度。
constexpr int learning_width_tolerance = 4;     // 同一行跨帧的赛宽容差。
constexpr int learning_center_limit = 18;        // 标定时赛道中线离图像中心不得超过 18 像素。
constexpr int learning_center_span = 8;          // 前瞻区域的中线跨度不得超过 8 像素。
constexpr int learning_min_rows = 20;            // 前瞻内至少有 20 行真实双边才开始学宽。

struct Point
{
    int x = -1;
    int y = -1;
};

struct EdgeWindow
{
    int first;
    int last;

    void narrow(int center, int radius)
    {
        first = std::max(first, center - radius);
        last = std::min(last, center + radius);
    }

    bool contains(int x) const
    {
        return x >= first && x <= last;
    }
};

EdgeWindow search_window(int width, int row, int outward, Point last_edge,
                         const TrackRow* rows, const TrackWidth* widths)
{
    EdgeWindow window{frame_margin, width - frame_margin};
    const bool right_reference = outward < 0 && rows[row].right >= 0 && widths[row].learned > 0;
    if (last_edge.x >= 0)
    {
        const int gap = std::min(last_edge.y - row, max_search_gap);
        int expected = last_edge.x;
        if (widths[row].learned > 0 && widths[last_edge.y].learned > 0)
        {
            // 直道向远处变窄，按已学的赛宽变化预测这一行的边线位置。
            expected += outward * (widths[row].learned - widths[last_edge.y].learned) / 2;
        }
        window.narrow(expected, search_margin + gap);
    }
    else if (!right_reference)
    {
        if (outward < 0)
        {
            window.last = width / 2;
        }
        else
        {
            window.first = width / 2;
        }
    }

    if (right_reference)
    {
        // 停车区和路内箭头会改变左侧轮廓，用右边线与已学赛宽排除这类候选。
        const int road_width = widths[row].learned;
        window.narrow(rows[row].right - road_width, std::max(search_margin, road_width / 8));
    }
    return window;
}

int edge_contrast(const std::uint8_t* line, int width, int x, int outward)
{
    if (x < sample_width || x > width - sample_width)
    {
        return 0;
    }
    int contrast = 0;
    for (int i = 0; i < sample_width; ++i)
    {
        contrast += line[x - 1 - i] - line[x + i];
    }
    return outward * contrast;
}

bool is_transition(const std::uint8_t* line, int x, int outward)
{
    return outward < 0 ? !line[x - 1] && line[x] : line[x - 1] && !line[x];
}

bool has_roadside(const std::uint8_t* roadside, int width, int x, int outward)
{
    if (roadside == nullptr)
    {
        return true;
    }

    int blue_pixels = 0;
    for (int distance = roadside_first; distance <= roadside_last; ++distance)
    {
        const int column = x + outward * distance;
        if (column >= 0 && column < width)
        {
            blue_pixels += roadside[column] != 0;
        }
    }
    return blue_pixels >= roadside_min_pixels;
}

bool has_seed_support(const std::uint8_t* gray, const std::uint8_t* binary,
                      const std::uint8_t* roadside, int width, int y, int x, int outward)
{
    // 只在起点重找时做连续行校验，避免把屏幕边缘或孤立标牌当成道路。
    for (int dy = 1; dy <= seed_support_rows; ++dy)
    {
        const auto* line = binary + (y - dy) * width;
        const auto* gray_line = gray + (y - dy) * width;
        const auto* ground_line = roadside ? roadside + (y - dy) * width : nullptr;
        const EdgeWindow window{std::max(frame_margin, x - 3 * dy),
                                std::min(width - frame_margin, x + 3 * dy)};
        bool seen = false;
        for (int candidate = window.first; candidate <= window.last; ++candidate)
        {
            if (is_transition(line, candidate, outward) &&
                has_roadside(ground_line, width, candidate, outward) &&
                edge_contrast(gray_line, width, candidate, outward) > min_contrast)
            {
                seen = true;
                break;
            }
        }
        if (!seen)
        {
            return false;
        }
    }
    return true;
}

Point find_seed(const std::uint8_t* gray, const std::uint8_t* binary,
                const std::uint8_t* roadside, int width, int y, int outward, const EdgeWindow& window)
{
    const auto* line = binary + y * width;
    const auto* gray_line = gray + y * width;
    const auto* ground_line = roadside ? roadside + y * width : nullptr;
    Point seed;
    int best = min_contrast;
    for (int x = window.first; x <= window.last; ++x)
    {
        if (!is_transition(line, x, outward))
        {
            continue;
        }
        const int contrast = edge_contrast(gray_line, width, x, outward);
        if (contrast > best && has_roadside(ground_line, width, x, outward) &&
            has_seed_support(gray, binary, roadside, width, y, x, outward))
        {
            best = contrast;
            seed = {outward < 0 ? x - 1 : x, y};
        }
    }
    return seed;
}

bool matches_edge(const std::uint8_t* gray_line, const std::uint8_t* roadside,
                  int width, int transition, int outward, const EdgeWindow& window)
{
    if (!window.contains(transition) || !has_roadside(roadside, width, transition, outward))
    {
        return false;
    }
    return std::max({edge_contrast(gray_line, width, transition - 1, outward),
                     edge_contrast(gray_line, width, transition, outward),
                     edge_contrast(gray_line, width, transition + 1, outward)}) > min_contrast;
}

void follow_edge(const std::uint8_t* gray, const std::uint8_t* binary, const std::uint8_t* roadside,
                 int width, int height, int far_row, int outward, int TrackRow::*edge,
                 TrackRow* rows, const TrackWidth* widths)
{
    // 沿用旧车的八邻点顺序，每次优先选更靠上的黑白交界点。
    const Point neighbors[] = {{0, 1}, {outward, 1}, {outward, 0}, {outward, -1},
                               {0, -1}, {-outward, -1}, {-outward, 0}, {-outward, 1}};
    Point point;
    Point previous;
    Point last_edge;
    int row = height - 2;
    for (int step = 0; row >= far_row && step < height * 3; ++step)
    {
        const auto window = search_window(width, row, outward, last_edge, rows, widths);
        const int transition = outward < 0 ? point.x + 1 : point.x;
        const auto* ground_line = roadside ? roadside + row * width : nullptr;
        if (point.x < 0 || (point.y == row &&
            !matches_edge(gray + row * width, ground_line, width, transition, outward, window)))
        {
            point = find_seed(gray, binary, roadside, width, row, outward, window);
            previous = {};
            if (point.x < 0)
            {
                --row;
                continue;
            }
        }

        if (point.y == row)
        {
            rows[row].*edge = point.x - outward;
            last_edge = {outward < 0 ? point.x + 1 : point.x, row};
            --row;
        }

        if (point.x < 1 || point.x >= width - 1)
        {
            point = {};
            continue;
        }
        Point best{-1, height};
        for (int i = 0; i < 8; ++i)
        {
            const Point black{point.x + neighbors[i].x, point.y + neighbors[i].y};
            const Point white{point.x + neighbors[(i + 1) % 8].x, point.y + neighbors[(i + 1) % 8].y};
            if (black.y > point.y || black.y < far_row ||
                (black.x == previous.x && black.y == previous.y))
            {
                continue;
            }
            if (!binary[black.y * width + black.x] && binary[white.y * width + white.x]
                && black.y < best.y)
            {
                best = black;
            }
        }
        previous = point;
        point = best;
    }
}

bool has_pair(const TrackRow& row)
{
    return row.left >= 0 && row.right - row.left >= sample_width * 2;
}

bool looks_straight(const TrackRow* rows, int width, int far_row, int near_row)
{
    int count = 0;
    int leftmost_center = width;
    int rightmost_center = 0;
    const int image_center = (width - 1) / 2;
    for (int y = far_row; y <= near_row; ++y)
    {
        if (!has_pair(rows[y]))
        {
            continue;
        }
        const int center = (rows[y].left + rows[y].right) / 2;
        if (std::abs(center - image_center) > learning_center_limit)
        {
            return false;
        }
        leftmost_center = std::min(leftmost_center, center);
        rightmost_center = std::max(rightmost_center, center);
        ++count;
    }
    return count >= learning_min_rows && rightmost_center - leftmost_center <= learning_center_span;
}

void learn_widths(const TrackRow* rows, TrackWidth* widths, int width, int height,
                  int far_row, int near_row)
{
    const bool straight = looks_straight(rows, width, far_row, near_row);
    for (int y = far_row; y < height - 1; ++y)
    {
        auto& memory = widths[y];
        if (memory.learned > 0)
        {
            continue;
        }
        if (!straight || !has_pair(rows[y]))
        {
            memory.stable_frames = 0;
            continue;
        }

        const int road_width = rows[y].right - rows[y].left;
        if (memory.stable_frames > 0 && std::abs(road_width - memory.candidate) <= learning_width_tolerance)
        {
            ++memory.stable_frames;
        }
        else
        {
            memory.stable_frames = 1;
        }
        memory.candidate = road_width;
        if (memory.stable_frames >= learning_frames)
        {
            // 标定成功后冻结，停车区的扩宽不能反复写进赛宽表。
            memory.learned = road_width;
        }
    }
}
}

TrackResult find_track(const std::uint8_t* gray, std::uint8_t* binary,
                       int width, int height, TrackRow* rows, TrackWidth* widths,
                       const std::uint8_t* roadside)
{
    TrackResult result;
    if (width < 2 * frame_margin + 1 || height < 6)
    {
        return result;
    }
    std::fill_n(rows, height, TrackRow{});
    // 搜边和直道赛宽学习沿用各自的范围。
    const int far_row = height * 45 / 100;  // 120 行时是 54
    const int near_row = height * 70 / 100; // 120 行时是 84
    const int steering_first_row = height * 70 / 100 + 1; // 120 行画面从第 91 行开始算转向。
    const int steering_split_row = steering_first_row + (height - 1 - steering_first_row) / 2;

    // 沿用旧车的八邻点滤波门槛，去掉二值图中孤立的点。
    for (int y = far_row - 1; y < height - 1; ++y)
    {
        for (int x = 1; x < width - 1; ++x)
        {
            const int i = y * width + x;
            const int whites = binary[i - width - 1] + binary[i - width] + binary[i - width + 1]
                             + binary[i - 1] + binary[i + 1]
                             + binary[i + width - 1] + binary[i + width] + binary[i + width + 1];
            if (whites >= 5)
            {
                binary[i] = 1;
            }
            else if (whites <= 2)
            {
                binary[i] = 0;
            }
        }
    }

    // 先追两处干扰中较稳定的右边线，再用它约束左边候选。
    follow_edge(gray, binary, roadside, width, height, far_row, 1, &TrackRow::right, rows, widths);
    follow_edge(gray, binary, roadside, width, height, far_row, -1, &TrackRow::left, rows, widths);
    learn_widths(rows, widths, width, height, far_row, near_row);

    int center_sum_twice = 0;
    int front_center_sum_twice = 0;
    int front_rows = 0;
    for (int y = far_row; y < height - 1; ++y)
    {
        auto& row = rows[y];
        const int road_width = widths[y].learned;
        const bool paired = has_pair(row);
        if (road_width > 0 && y >= steering_first_row)
        {
            ++result.learned_rows;
        }
        int center_twice;
        if (paired)
        {
            center_twice = row.left + row.right;
        }
        else if (row.right >= 0 && road_width > 0)
        {
            // 只剩右边时减去本行半赛宽，停车口继续以右边线为准。
            center_twice = 2 * row.right - road_width;
        }
        else if (row.left >= 0 && road_width > 0)
        {
            // 只剩左边时加上本行半赛宽，推算只用于中线。
            center_twice = 2 * row.left + road_width * 130 / 100;
        }
        else
        {
            continue;
        }
        if (center_twice < 0 || center_twice > 2 * (width - 1))
        {
            continue;
        }

        row.center = center_twice / 2;
        if (y >= steering_first_row)
        {
            center_sum_twice += center_twice;
            ++result.valid_rows;
            if (y < steering_split_row)
            {
                front_center_sum_twice += center_twice;
                ++front_rows;
            }
            if (!paired)
            {
                ++result.single_rows;
            }
        }
    }
    if (result.valid_rows >= min_path_rows)
    {
        result.error_px = (static_cast<float>(center_sum_twice) / result.valid_rows - (width - 1)) * 0.5f;
        const int back_rows = result.valid_rows - front_rows;
        if (front_rows >= min_path_rows / 2 && back_rows >= min_path_rows / 2)
        {
            // 同一帧内看中线往哪边延伸，提前给舵，直道平移时这项接近零。
            const float front_center = 0.5f * front_center_sum_twice / front_rows;
            const float back_center = 0.5f * (center_sum_twice - front_center_sum_twice) / back_rows;
            result.error_px += steering_preview_gain * (front_center - back_center);
        }
        result.valid = true;
    }
    return result;
}
