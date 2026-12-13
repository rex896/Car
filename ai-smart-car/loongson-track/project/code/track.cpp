#include "track.hpp"

#include <algorithm>
#include <cstdlib>
#include <cmath>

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
constexpr int learning_min_rows = 20;           // 近端判直所需双边行数，与逐行学宽范围分开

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

// 沿白道内沿绕行。back 是紧邻当前点的外侧黑点，左右边按相反方向绕邻域。
// 允许同一行横走和局部向下折返，不将断开后的新起点拼成一条边。
bool next_boundary(const std::uint8_t* binary, int width, int height, int far_row,
                   int outward, Point& point, Point& back)
{
    constexpr Point offsets[] = {
        {1, 0}, {1, 1}, {0, 1}, {-1, 1}, {-1, 0}, {-1, -1}, {0, -1}, {1, -1}
    };
    int start = 0;
    while (start < 8 && (point.x + offsets[start].x != back.x ||
                         point.y + offsets[start].y != back.y))
    {
        ++start;
    }
    if (start == 8) return false;

    for (int i = 1; i < 8; ++i)
    {
        const auto& step = offsets[(start - outward * i + 8) % 8];
        const Point next{point.x + step.x, point.y + step.y};
        if (next.x < 0 || next.x >= width || next.y < far_row || next.y >= height)
        {
            return false;
        }
        if (binary[next.y * width + next.x])
        {
            point = next;
            return true;
        }
        back = next;
    }
    return false;
}

// 斜边接近水平时，左右灰度差会减小，补查上暗下亮的纵向灰度差。
bool strong_edge(const std::uint8_t* gray, int width, int height, Point point, int outward)
{
    const int transition = point.x + (outward > 0 ? 1 : 0);
    const auto* line = gray + point.y * width;
    for (int dx = -1; dx <= 1; ++dx)
    {
        if (edge_contrast(line, width, transition + dx, outward) > min_contrast)
            return true;
    }
    if (point.y < sample_width || point.y + sample_width > height) return false;
    int contrast = 0;
    for (int i = 0; i < sample_width; ++i)
        contrast += line[point.x + i * width] - line[point.x - (i + 1) * width];
    return contrast > min_contrast;
}

void follow_edge(const std::uint8_t* gray, const std::uint8_t* binary,
                 int width, int height, int far_row, int outward, int TrackRow::*edge,
                 TrackRow* rows, std::vector<EdgePoint>* contour)
{
    if (contour) contour->clear();
    Point last_edge;
    int row = height - 2;
    // 限制闭合噪点和反复重找的最大工作量。
    int budget = 4 * (width + height);
    while (row >= far_row && budget > 0)
    {
        const auto window = search_window_at_row(width, row, outward, last_edge);
        Point back = find_seed(gray, binary, width, row, outward, window);
        if (back.x < 0)
        {
            --row;
            continue;
        }

        Point point{back.x - outward, row};
        const Point start = point;
        bool first = true;
        int weak_steps = 0;
        while (budget-- > 0)
        {
            if (point.x < frame_margin || point.x >= width - frame_margin) break;
            const bool strong = first || strong_edge(gray, width, height, point, outward);
            if (strong) weak_steps = 0;
            else if (++weak_steps > sample_width) break;

            if (contour) contour->push_back({point.x, point.y, first});
            first = false;
            // 只取第一次到达的可信行点，横走或回折时不覆盖已有的转向数据。
            if (point.y <= row && strong)
            {
                rows[point.y].*edge = point.x;
                last_edge = {point.x + (outward > 0 ? 1 : 0), point.y};
                row = point.y - 1;
            }
            if (!next_boundary(binary, width, height, far_row, outward, point, back)) break;
            if (point.x == start.x && point.y == start.y) break;
        }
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
 * 近端 20 行确认直道；向远处逐行学习，每行独立记全宽，补线时再取半宽。
 * 连续 learning_frames 帧差不多才冻结；widths[] 跨帧保留，学成后不改。
 */
void learn_widths(const TrackRow* rows, TrackWidth* widths, int width, int height)
{
    const int band_last = height - 2;
    const int band_first =
        std::max(0, band_last - learning_min_rows + 1);  // 近处 20 行
    const bool straight = looks_straight(rows, width, band_first, band_last);
    // 远处提前入弯时，不把偏离直道中心的双边冻结进宽度表。
    const int center = (width - 1) / 2;
    for (int y = 0; y <= band_last; ++y)
    {
        auto& memory = widths[y];
        if (memory.learned > 0)
        {
            continue;  // 这行已经标定成功，不再改
        }
        if (!straight || !has_pair(rows[y]) ||
            std::abs((rows[y].left + rows[y].right) / 2 - center) > learning_center_limit)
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
                       const std::uint8_t* roadside, bool allow_learn, TrackContours* contours)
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
    follow_edge(gray, binary, width, height, far_row, 1, &TrackRow::right, rows,
                contours ? &contours->right : nullptr);
    follow_edge(gray, binary, width, height, far_row, -1, &TrackRow::left, rows,
                contours ? &contours->left : nullptr);

    // ----- 允许学宽时自动判直，已学各行保持到本次程序结束 -----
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
            result.bend_px = std::abs(front_center - back_center);
            result.error_px +=
                CAR_STEER_PREVIEW_GAIN * (front_center - back_center);
        }
        result.valid = true;
    }
    return result;
}

static_assert(CAR_CURVE_ENTER > CAR_CURVE_EXIT && CAR_CURVE_EXIT > 0,
              "入弯阈值应大于出弯阈值，且出弯阈值必须为正");
static_assert(CAR_STRAIGHT_SPEED >= CAR_CURVE_SPEED && CAR_CURVE_SPEED > 0,
              "直道速度应不低于弯道速度，两档均须为正数");

void RoadSpeed::update(float bend_px, bool zebra_visible)
{
    // 过斑马线沿用进线前速度，条纹不能参与直弯判断。
    if (zebra_visible)
    {
        confirmations_ = 0;
        return;
    }
    // 任一段中线不足时用弯道低速，避免把未知方向当成直道加速。
    if (bend_px < 0.0f)
    {
        curve_ = true;
        confirmations_ = 0;
        return;
    }

    const bool switch_requested = curve_ ? bend_px < CAR_CURVE_EXIT : bend_px > CAR_CURVE_ENTER;
    confirmations_ = switch_requested ? confirmations_ + 1 : 0;
    if (confirmations_ >= (curve_ ? 3 : 2))
    {
        curve_ = !curve_;
        confirmations_ = 0;
    }
}
