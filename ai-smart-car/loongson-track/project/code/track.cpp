#include "track.hpp"

#include <algorithm>
#include <cstdlib>

/*
 * track.cpp —— 核心循迹 + 学宽/半宽补线
 * 流程：滤波 → 爬边 → 直道学宽 → 双边或单边半宽中线 → error_px（含弯道前瞻）
 * 尚未加：蓝底
 */

namespace
{
constexpr int sample_width = 4;                 // 算灰度差时左右各看几个点
constexpr int min_contrast = 20 * sample_width; // 灰度差小于此值不认边
constexpr int search_margin = 8;                // 跟着上一边走时的搜索半宽
constexpr int frame_margin = 12;                // 左右边缘各留 12 像素，减少画幅截断被当成赛道边线
constexpr int max_search_gap = 6;               // 丢边后搜索窗最多放宽几行
// ----- 学宽（对齐旧车）-----
constexpr int learning_frames = 3;              // 连续稳定几帧才写入 learned
constexpr int learning_width_tolerance = 4;     // 同行跨帧宽度容差（像素）
constexpr int learning_center_limit = 18;       // 标定时中线离画面中心不超过此值
constexpr int learning_center_span = 8;         // 前瞻带内中线左右摆动不超过此值
constexpr int learning_min_rows = 20;           // 学宽用近端这么多行；双边够数且够直才写入

// 像素坐标；x/y 为 -1 表示无效
struct Point
{
    int x = -1;
    int y = -1;
};

// 本行允许搜索的 x 区间
struct EdgeWindow
{
    int first;  // 左边界（含）
    int last;   // 右边界（含）

    // 把窗口收窄到 center±radius
    void narrow(int center, int radius)
    {
        first = std::max(first, center - radius);  // 左端不能小于 center-radius
        last = std::min(last, center + radius);      // 右端不能大于 center+radius
    }

    // x 是否落在窗口内
    bool contains(int x) const
    {
        return x >= first && x <= last;
    }
};

/*
 * 决定本行在哪些 x 里找边：
 * 有上一边 → 在附近窄窗（丢几行就略放宽）；没有 → 右半找右 / 左半找左
 */
EdgeWindow search_window_at_row(int width, int row, int outward, Point last_edge)
{
    EdgeWindow window{frame_margin, width - frame_margin};  // 先去掉左右边框
    if (last_edge.x >= 0)
    {
        const int gap = std::min(last_edge.y - row, max_search_gap);  // 与上一边隔了几行
        window.narrow(last_edge.x, search_margin + gap);              // 在上一边附近搜
    }
    else if (outward < 0)
    {
        window.last = width / 2;   // 尚无上一边：左边只看左半
    }
    else
    {
        window.first = width / 2;  // 尚无上一边：右边只看右半
    }
    return window;
}

// 边界左右灰度差；越大越像真边
int edge_contrast(const std::uint8_t* line, int width, int x, int outward)
{
    if (x < sample_width || x > width - sample_width)  // 太靠边采不够点
    {
        return 0;
    }
    int contrast = 0;  // 累加左右灰度差
    for (int i = 0; i < sample_width; ++i)
    {
        contrast += line[x - 1 - i] - line[x + i];  // 左侧点减右侧点
    }
    return outward * contrast;  // 统一左右边符号
}

// 二值图是否黑白交界：右=左白右黑；左=左黑右白
bool is_transition(const std::uint8_t* line, int x, int outward)
{
    return outward < 0 ? (!line[x - 1] && line[x]) : (line[x - 1] && !line[x]);
}

// 在一行 window 内找对比度最大的交界，作为爬边起点
Point find_seed(const std::uint8_t* gray, const std::uint8_t* binary,
                int width, int y, int outward, const EdgeWindow& window)
{
    const auto* line = binary + y * width;      // 本行二值
    const auto* gray_line = gray + y * width;   // 本行灰度
    Point seed;                                 // 默认无效
    int best = min_contrast;                    // 必须超过门槛才更新
    for (int x = window.first; x <= window.last; ++x)
    {
        if (!is_transition(line, x, outward))   // 不是交界就跳过
        {
            continue;
        }
        const int contrast = edge_contrast(gray_line, width, x, outward);
        if (contrast > best)                    // 更“像边”的交界
        {
            best = contrast;
            seed = {outward < 0 ? x - 1 : x, y};  // 记黑点侧坐标（与旧工程一致）
        }
    }
    return seed;
}

// 当前交界是否仍像真边（窗内 + 对比度够）
bool matches_edge(const std::uint8_t* gray_line, int width, int transition,
                  int outward, const EdgeWindow& window)
{
    if (!window.contains(transition))           // 跑出允许范围
    {
        return false;
    }
    // 交界及左右各一列，有一个对比度够就行
    const int c0 = edge_contrast(gray_line, width, transition - 1, outward);
    const int c1 = edge_contrast(gray_line, width, transition, outward);
    const int c2 = edge_contrast(gray_line, width, transition + 1, outward);
    return std::max(c0, std::max(c1, c2)) > min_contrast;
}

/*
 * 八邻域沿轮廓往上爬。
 * outward=+1 写 rows[].right；-1 写 rows[].left。
 * TrackRow::*edge 是成员指针，用来选择写 left 还是 right。
 */
void follow_edge(const std::uint8_t* gray, const std::uint8_t* binary,
                 int width, int height, int far_row, int outward, int TrackRow::*edge,
                 TrackRow* rows)
{
    // 绕当前点的 8 个邻居偏移；顺序让“更靠上”的优先
    const Point neighbors[] = {
        {0, 1}, {outward, 1}, {outward, 0}, {outward, -1},
        {0, -1}, {-outward, -1}, {-outward, 0}, {-outward, 1}
    };
    Point point;       // 当前黑点
    Point previous;    // 上一步（防来回抖）
    Point last_edge;   // 上一行成功写入的边
    int row = height - 2;  // 从近处往远爬

    for (int step = 0; row >= far_row && step < height * 3; ++step)
    {
        const auto window = search_window_at_row(width, row, outward, last_edge);
        const int transition = outward < 0 ? point.x + 1 : point.x;  // 交界列

        // 没点，或本行点已不像边 → 重新定点
        if (point.x < 0 ||
            (point.y == row &&
             !matches_edge(gray + row * width, width, transition, outward, window)))
        {
            point = find_seed(gray, binary, width, row, outward, window);
            previous = {};
            if (point.x < 0)                    // 这行找不到起点
            {
                --row;
                continue;
            }
        }

        // 点落在本行 → 写入 left/right，准备上一行
        if (point.y == row)
        {
            rows[row].*edge = point.x - outward;  // 写成边线 x
            last_edge = {outward < 0 ? point.x + 1 : point.x, row};
            --row;
        }

        if (point.x < 1 || point.x >= width - 1)  // 贴边无法再扩邻居
        {
            point = {};
            continue;
        }

        // 在 8 邻域找：黑点旁是白点，且 y 更小（更靠画面上方）
        Point best{-1, height};
        for (int i = 0; i < 8; ++i)
        {
            const Point black{point.x + neighbors[i].x, point.y + neighbors[i].y};
            const Point white{point.x + neighbors[(i + 1) % 8].x,
                              point.y + neighbors[(i + 1) % 8].y};
            // 黑点和白点都要在画面内，确认后才能读二值图。
            if (black.y > point.y || black.y < far_row || black.y >= height ||
                black.x < 0 || black.x >= width ||
                white.x < 0 || white.x >= width ||
                white.y < 0 || white.y >= height)
            {
                continue;
            }
            if (black.x == previous.x && black.y == previous.y)  // 别退回上一步
            {
                continue;
            }
            if (!binary[black.y * width + black.x] &&             // 黑
                binary[white.y * width + white.x] &&               // 旁白
                black.y < best.y)                                 // 更靠上
            {
                best = black;
            }
        }
        previous = point;
        point = best;  // 可能无效，下轮会重新 find_seed
    }
}

// 左右都有，且宽度够一点点
bool has_pair(const TrackRow& row)
{
    return row.left >= 0 && row.right - row.left >= sample_width * 2;
}

/*
 * ========== looks_straight ==========
 * 指定行带里：双边够多、中线靠近画面中心、左右摆动不大 → 当作正对直道，允许学宽。
 */
bool looks_straight(const TrackRow* rows, int width, int far_row, int near_row)
{
    int count = 0;                         // 双边有效行数
    int leftmost_center = width;           // 这段里中线最左
    int rightmost_center = 0;              // 这段里中线最右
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
            return false;  // 车身明显偏了，别学（弯道宽度会虚高）
        }
        leftmost_center = std::min(leftmost_center, center);
        rightmost_center = std::max(rightmost_center, center);
        ++count;
    }
    return count >= learning_min_rows &&
           rightmost_center - leftmost_center <= learning_center_span;
}

/*
 * ========== learn_widths ==========
 * 只用画面最靠下的 learning_min_rows 行判定/写入赛宽（近端更稳，远段常凑不满双边）。
 * 连续 learning_frames 帧差不多才冻结；widths[] 跨帧保留，学成后不改。
 */
void learn_widths(const TrackRow* rows, TrackWidth* widths, int width, int height)
{
    const int band_last = height - 2;
    const int band_first =
        std::max(0, band_last - learning_min_rows + 1);  // 近处 20 行
    const bool straight = looks_straight(rows, width, band_first, band_last);
    for (int y = band_first; y <= band_last; ++y)
    {
        auto& memory = widths[y];
        if (memory.learned > 0)
        {
            continue;  // 这行已经标定成功，不再改
        }
        if (!straight || !has_pair(rows[y]))
        {
            memory.stable_frames = 0;  // 弯道或没双边：打断连续计数
            continue;
        }

        const int road_width = rows[y].right - rows[y].left;
        if (memory.stable_frames > 0 &&
            std::abs(road_width - memory.candidate) <= learning_width_tolerance)
        {
            ++memory.stable_frames;  // 和上一帧候选差不多，加一票
        }
        else
        {
            memory.stable_frames = 1;  // 重新开始攒
        }
        memory.candidate = road_width;
        if (memory.stable_frames >= learning_frames)
        {
            memory.learned = road_width;  // 冻结本行赛宽
        }
    }
}
}  // namespace

TrackResult find_track(const std::uint8_t* gray, std::uint8_t* binary,
                       int width, int height, TrackRow* rows, TrackWidth* widths,
                       const std::uint8_t* roadside, bool allow_learn)
{
    (void)roadside;  // 蓝底以后再加

    TrackResult result;
    if (width < 2 * frame_margin + 1 || height < 6 || widths == nullptr)
    {
        return result;
    }
    std::fill_n(rows, height, TrackRow{});  // 每帧清边线；widths 不清理

    const int far_row = height * CAR_TRACK_FAR_PCT / 100;                  // 搜边最远
    const int steering_first_row = height * CAR_TRACK_NEAR_PCT / 100 + 1;  // 转向统计起点
    // 近端带再切两半：更远的一半叫 front，更近的一半叫 back，用来做前瞻
    const int steering_split_row =
        steering_first_row + (height - 1 - steering_first_row) / 2;

    // ----- 八邻域滤波（要读上一行，从第 1 行起）-----
    for (int y = std::max(1, far_row - 1); y < height - 1; ++y)
    {
        for (int x = 1; x < width - 1; ++x)
        {
            const int i = y * width + x;
            const int whites =
                binary[i - width - 1] + binary[i - width] + binary[i - width + 1] +
                binary[i - 1] + binary[i + 1] +
                binary[i + width - 1] + binary[i + width] + binary[i + width + 1];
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

    // ----- 先爬右边，再爬左边 -----
    follow_edge(gray, binary, width, height, far_row, 1, &TrackRow::right, rows);
    follow_edge(gray, binary, width, height, far_row, -1, &TrackRow::left, rows);

    // ----- 仅 KEY1 按住时学宽；松开保持已学结果 -----
    if (allow_learn)
    {
        learn_widths(rows, widths, width, height);
    }

    // ----- 双边 / 单边半宽 → 中线 → 近端误差 + 前瞻 -----
    // center_twice = 2*center，避免反复 /2 丢精度；单边时用 learned 推另一侧
    int center_sum_twice = 0;
    int front_center_sum_twice = 0;  // 近端带里更远那一半
    int front_rows = 0;
    for (int y = far_row; y < height - 1; ++y)
    {
        auto& row = rows[y];
        const int road_width = widths[y].learned;
        const bool paired = has_pair(row);

        if (road_width > 0 && y >= steering_first_row)
        {
            ++result.learned_rows;  // 近端已学宽的行数（状态栏 Cal）
        }

        int center_twice;
        if (paired)
        {
            center_twice = row.left + row.right;  // 2*((L+R)/2)
        }
        else if (row.right >= 0 && road_width > 0)
        {
            // 只有右边：中线 = 右边 - 1.2×半宽
            center_twice = 2 * row.right - road_width * 120 / 100;
        }
        else if (row.left >= 0 && road_width > 0)
        {
            // 只有左边：中线 = 左边 + 1.2×半宽
            center_twice = 2 * row.left + road_width * 120 / 100;
        }
        else
        {
            continue;  // 没边，或有单边但还没学到宽
        }

        if (center_twice < 0 || center_twice > 2 * (width - 1))
        {
            continue;  // 补出来飞出画面，丢掉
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
                ++result.single_rows;  // 靠半宽补出来的行
            }
        }
    }

    if (result.valid_rows >= CAR_MIN_PATH_ROWS)
    {
        // mean(center) - 画面中心；写成 twice 形式与旧车一致
        result.error_px =
            (static_cast<float>(center_sum_twice) / result.valid_rows - (width - 1)) * 0.5f;
        // 前瞻：同一帧看中线往哪拐；直道平移时 front≈back，这项≈0
        const int back_rows = result.valid_rows - front_rows;
        if (front_rows >= CAR_MIN_PATH_ROWS / 2 && back_rows >= CAR_MIN_PATH_ROWS / 2)
        {
            const float front_center =
                0.5f * static_cast<float>(front_center_sum_twice) / front_rows;
            const float back_center =
                0.5f * static_cast<float>(center_sum_twice - front_center_sum_twice) /
                back_rows;
            result.error_px +=
                CAR_STEER_PREVIEW_GAIN * (front_center - back_center);
        }
        result.valid = true;
    }
    return result;
}
