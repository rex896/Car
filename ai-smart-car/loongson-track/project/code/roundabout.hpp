#pragma once

#include "ipm_lines.hpp"

namespace ipm
{
// Crosswalk 左环：顺向驶过第一个开口，沿岛内沿左转；绕回交汇处靠右边出环。
// 所有判据使用俯视图坐标，行号越小越远。只读实测边线，不用辅助线判状态。
class Roundabout
{
    static constexpr int confirm_frames = 3; // 连续帧确认，防止单帧丢边切换
    static constexpr int extra_width = 7;    // 开口比直道多出的宽度（像素）
    static constexpr int straight_rows = 24; // 拟合右直边所需的支持行数
    static constexpr int wide_rows = 5;      // 确认左侧开口所需加宽行数
    static constexpr int straight_span = 8;  // 右边线远近横向差上限（像素）

    // 本图只有左环。两段急弯间要先看到弧度变缓，防止在环背面误出。
    enum class Stage { Road, Approach, Ready, Enter, First, Back, Return, Exit };
    Stage stage_ = Stage::Road;
    int streak_ = 0;

    struct Shape
    {
        static constexpr int far_row = 23;
        static constexpr int near_row = 58;
        float far_x, near_x;
        int paired = 0;  // 近处接近正常赛宽的双边行
        int bend = 0;    // 外沿相对近端明显左弯的行
        int distant = 0; // 环背部内沿偶尔出框，外沿会重新延伸到远处
        int straight = 0;
        int wide = 0;
        int entry_wide = 0; // 第二个开口只看已靠近车头的加宽行

        // 用两段右边线估计主路方向，剔除爬边折返到左侧的点。
        static float mean_right(const Rows& edge, int middle)
        {
            float sum = 0;
            int count = 0;
            for (int y = middle - 6; y <= middle + 6; ++y)
            {
                if (edge[y] < axis - 4 || edge[y] > axis + 35) continue;
                sum += edge[y];
                ++count;
            }
            return count >= 4 ? sum / count : -1;
        }

        float rail(int y) const
        {
            return far_x + (near_x - far_x) * (y - far_row) / (near_row - far_row);
        }

        explicit Shape(const Preview& path)
            : far_x(mean_right(path.right.edge, far_row)), near_x(mean_right(path.right.edge, near_row))
        {
            const bool aligned = far_x >= 0 && near_x >= 0 &&
                                 std::abs(near_x - far_x) <= straight_span;
            for (int y = 15; y <= 66; ++y)
            {
                const float l = path.left.edge[y], r = path.right.edge[y];
                if (y >= 42 && l >= 0 && std::abs(r - l - 2 * half_width) < 6) ++paired;
                if (y >= 30 && y <= 55 && r >= 0 && r < std::max(near_x - 15, axis - 10)) ++bend;
                if (y <= 32 && r >= axis - 32 && r <= axis + 32) ++distant;
                if (!aligned) continue;
                if (std::abs(rail(y) - r) <= 2) ++straight;
                if (l >= 0 && rail(y) - l > 2 * half_width + extra_width)
                {
                    ++wide;
                    if (y >= CAR_IN_OPEN_ROW) ++entry_wide;
                }
            }
        }

        bool main_road() const { return straight >= straight_rows; }
        bool opening() const { return main_road() && wide >= wide_rows; }
        bool sharp() const { return bend >= 4 && paired < 6; }

        // 车头略偏时内沿可能始终不入画，允许用延伸到远处的缓弯外沿确认环背。
        bool at_back() const
        {
            return paired >= 10 ||
                   (distant >= 7 && near_x >= 0 && near_x < axis + 3 && bend <= 8);
        }

        bool second_bend() const
        {
            return sharp() && (near_x >= axis + 5 || distant < 6 || bend > 8);
        }
    };

    void confirm(bool seen, Stage next)
    {
        streak_ = seen ? streak_ + 1 : 0;
        if (streak_ >= confirm_frames)
        {
            stage_ = next;
            streak_ = 0;
        }
    }

    // IN 从图底向上找最靠近车头的稳定中线，R2 只在原来的 52～72 行找外沿补线。
    static Point near_turn(const Rows& offset, Stage stage)
    {
        const bool entering = stage == Stage::Enter;
        const int bottom = entering ? height - 1 : 72;
        const int top = entering ? target_row : 52;
        const int max_gap = entering ? 2 : 4;   // IN 允许投影后缺一行
        const int max_jump = entering ? 4 : 8;  // 相邻有效点的最大横向跳变（像素）
        float sum_x = 0, sum_y = 0;
        int count = 0, last = -1, first = -1;
        for (int y = bottom; y >= top; --y)
        {
            if (offset[y] < 0) continue;
            if (last >= 0 && (last - y > max_gap || std::abs(offset[last] - offset[y]) > max_jump))
            {
                if (count >= 3) break;
                count = 0;
                sum_x = sum_y = 0;
            }
            if (count == 0) first = y;
            last = y;
            sum_x += offset[y];
            sum_y += y;
            ++count;
            // 黄点落在最下面的可信行，横坐标取最近 3 点平均以抑制单点抖动。
            if (entering && count == 3) return {sum_x / count, float(first)};
        }
        if (count >= 3) return {sum_x / count, sum_y / count};
        return {};
    }

    // 环背只有一条斜右边线时，检查它能否从远处平缓地延伸到近处。
    // 各端取三个实测点中横坐标居中的点，减小边线端点跳变的影响。
    static int anchor(const Rows& right, int first, int step)
    {
        int rows[3];
        int count = 0;
        for (int i = 0; i < 12; ++i)
        {
            const int y = first + i * step;
            if (right[y] < 0) continue;
            rows[count++] = y;
            if (count == 3)
            {
                std::sort(rows, rows + 3, [&](int a, int b) { return right[a] < right[b]; });
                return rows[1];
            }
        }
        return -1;
    }

    static bool gentle_outer(const Rows& right)
    {
        const int far = anchor(right, 15, 1);
        const int near = anchor(right, 66, -1);
        if (far < 0 || near < 0 || near - far < 36) return false;

        const float slope = (right[near] - right[far]) / (near - far);
        if (slope < -0.15f || slope > 1.2f) return false;
        // 横向偏差在 4 像素内的点至少占 80%，并且中间不能断成两段。
        int support = 0, total = 0, last = far;
        for (int y = far; y <= near; ++y)
        {
            if (right[y] < 0) continue;
            ++total;
            const float expected = right[far] + slope * (y - far);
            if (std::abs(right[y] - expected) > 4) continue;
            if (y - last > 8) return false;
            last = y;
            ++support;
        }
        return support >= 20 && support * 5 >= total * 4;
    }

    void advance(const Shape& s, const Rows& right)
    {
        switch (stage_)
        {
        case Stage::Road:
            confirm(s.opening(), Stage::Approach);
            break;
        case Stage::Approach:
            // 两个开口间有一段正常宽度，先等第一个开口移出。
            confirm(s.main_road() && s.paired >= 10 && s.wide < wide_rows - 1, Stage::Ready);
            break;
        case Stage::Ready:
            // 远处刚露出支路时继续沿右直边走，开口靠近后才开始连续确认。
            static_assert(CAR_IN_OPEN_ROW >= 15 && CAR_IN_OPEN_ROW + wide_rows - 1 <= 66,
                          "入环起算行需在扫线范围内并留够开口确认行数");
            confirm(s.main_road() && s.entry_wide >= wide_rows, Stage::Enter);
            break;
        case Stage::Enter:
            confirm(s.sharp(), Stage::First);
            break;
        case Stage::First:
            confirm(s.at_back() || gentle_outer(right), Stage::Back);
            break;
        case Stage::Back:
            // 椭圆背面也会显得很宽，经过第二个急弯后才允许出环。
            // 同一条斜长边线不能重复当作第二个急弯。
            confirm(s.second_bend() && !gentle_outer(right), Stage::Return);
            break;
        case Stage::Return:
            confirm(s.main_road() && (s.wide >= wide_rows || s.paired < 6), Stage::Exit);
            break;
        case Stage::Exit:
            confirm(s.paired >= 12 && !s.opening(), Stage::Road);
            break;
        }
    }

public:
    bool active() const { return stage_ != Stage::Road; }

    // 入口先保证车头转向左支路，进入第一弯后再按弯道下限跟线。
    int minimum_left() const
    {
        if (stage_ == Stage::Enter) return CAR_IN_MIN_LEFT;
        if (stage_ == Stage::First) return CAR_R1_MIN_LEFT;
        return 0;
    }

    const char* label() const
    {
        static constexpr const char* labels[] = {"ROAD", "PRE", "RDY", "IN", "R1", "BACK", "R2", "OUT"};
        return labels[static_cast<int>(stage_)];
    }

    void update(Preview& path, bool zebra)
    {
        if (zebra)
        {
            // 本图斑马线均在环外。条纹期间暂停确认，避免行人和黑条触发入口。
            streak_ = 0;
            return;
        }
        const Shape shape(path);
        advance(shape, path.right.edge);
        if (stage_ == Stage::Road) return;

        if ((stage_ == Stage::Approach || stage_ == Stage::Ready || stage_ == Stage::Exit)
            && shape.main_road())
        {
            // 首个开口以及绕回后的出口均沿主路。只在实测直边覆盖范围内补线。
            path.center.fill(-1);
            for (int y = 17; y <= 64; ++y) path.center[y] = shape.rail(y) - half_width;
        }
        else if (stage_ == Stage::Enter)
        {
            const Point inner = select_target(path.left.offset);
            if (inner.valid() && inner.x < axis)
                path.center = path.left.offset;
            else if (shape.main_road() && shape.paired < 6)
            {
                // 入环时岛内沿暂时出框，沿主路右边定位，向左支路补一条斜线。
                path.center.fill(-1);
                for (int y = 32; y <= 64; ++y)
                    path.center[y] = shape.rail(y) - half_width * (1 + (64 - y) / 20.f);
            }
        }
        else if ((stage_ == Stage::First || stage_ == Stage::Back || stage_ == Stage::Return) &&
                 shape.sharp())
        {
            const Point outer = select_target(path.right.offset);
            if (outer.valid() && outer.x < axis) path.center = path.right.offset;
        }
        // 入环近处没有稳定线段时，退回原来的动态前瞻。
        if (stage_ == Stage::Enter)
        {
            path.target = near_turn(path.center, stage_);
            if (path.target.valid()) return;
        }
        path.target = select_target(path.center);
        if (stage_ == Stage::Return && shape.paired < 6 && !shape.main_road() &&
            (!path.target.valid() || path.target.x >= axis))
        {
            const Point close = near_turn(path.right.offset, stage_);
            if (close.valid() && close.x < axis)
            {
                path.center = path.right.offset;
                path.target = close;
            }
        }
    }
};
}
