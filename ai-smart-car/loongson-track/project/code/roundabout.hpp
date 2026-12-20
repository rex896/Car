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
    static constexpr int straight_span = 8;  // 入环前右边线远近横向差上限（像素）
    static constexpr int exit_span = 11;     // 出环允许车头略斜，值越大越早接受斜直边

    // 本图只有左环。整圈保持 R1，重新看到出口后直接切换到 OUT。
    enum class Stage { Road, Approach, Ready, Enter, Ring, Exit };
    Stage stage_ = Stage::Road;
    int streak_ = 0; // 入环时记连续帧数，出环时记前一次命中还能保留几帧

    struct Shape
    {
        static constexpr int far_row = 23;
        static constexpr int near_row = 58;
        float far_x, near_x;
        int paired = 0;  // 近处接近正常赛宽的双边行
        int bend = 0;    // 外沿相对近端明显左弯的行
        int straight = 0;
        int wide = 0;
        int entry_wide = 0; // 第二个开口只看已靠近车头的加宽行

        // 用两段右边线估计主路方向，剔除爬边折返到左侧的点。
        static float mean_right(const Rows& edge, int middle, float min_x)
        {
            float sum = 0;
            int count = 0;
            for (int y = middle - 6; y <= middle + 6; ++y)
            {
                if (edge[y] < min_x || edge[y] > axis + 35) continue;
                sum += edge[y];
                ++count;
            }
            return count >= 4 ? sum / count : -1;
        }

        float rail(int y) const
        {
            return far_x + (near_x - far_x) * (y - far_row) / (near_row - far_row);
        }

        // 绕回主路时远处右边线可能跨过中轴，近处仍须在车头右侧附近。
        Shape(const Preview& path, bool exiting)
            : far_x(mean_right(path.right.edge, far_row, axis - (exiting ? 30 : 4))),
              near_x(mean_right(path.right.edge, near_row, axis - 4))
        {
            const bool aligned = far_x >= 0 && near_x >= 0 &&
                                 std::abs(near_x - far_x) <= (exiting ? exit_span : straight_span);
            for (int y = 15; y <= 66; ++y)
            {
                const float l = path.left.edge[y], r = path.right.edge[y];
                if (y >= 42 && l >= 0 && std::abs(r - l - 2 * half_width) < 6) ++paired;
                if (y >= 30 && y <= 55 && r >= 0 && r < std::max(near_x - 15, axis - 10)) ++bend;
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

        bool exit_visible(const Rows& right) const
        {
            if (sharp() || !main_road() || (wide < wide_rows && paired >= 6)) return false;

            // 先看右直边能否延伸到最远端。
            int far_hits = 0;
            for (int y = 3; y < 15; ++y)
            {
                if (right[y] >= 0 && std::abs(right[y] - rail(y)) <= 1.f) ++far_hits;
            }
            if (far_hits >= 3) return true;

            // 远端稀疏时看第 15～66 行。比较中段和两端相对拟合线的平均偏移，
            // 直边即使倾斜也接近零，环背的缓弯则会向一侧鼓出。
            float middle_sum = 0, ends_sum = 0;
            int middle_count = 0, ends_count = 0;
            for (int y = 15; y <= 66; ++y)
            {
                const float dx = right[y] - rail(y);
                if (std::abs(dx) > 2.f) continue;
                if (y >= 32 && y <= 49)
                {
                    middle_sum += dx;
                    ++middle_count;
                }
                else if (y <= 26 || y >= 55)
                {
                    ends_sum += dx;
                    ++ends_count;
                }
            }
            if (middle_count < 8 || ends_count < 10) return false;
            // 向远处左倾更像环内弧线，收紧允许的弯曲量（俯视图像素）。
            const float tolerance = near_x > far_x ? 0.45f : 0.6f;
            return std::abs(middle_sum / middle_count - ends_sum / ends_count) <= tolerance;
        }

        bool sharp() const { return bend >= 4 && paired < 6; }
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

    // 出环最近三帧命中两次即可，切换当帧必须命中，避免丢帧时释放满舵。
    void confirm_exit(bool visible, Stage next)
    {
        if (visible && streak_ > 0)
        {
            stage_ = next;
            streak_ = 0;
            return;
        }
        streak_ = visible ? 2 : std::max(0, streak_ - 1);
    }

    // IN 从下往上取车头附近 3 个稳定点，允许投影后缺一行。
    static Point entry_target(const Rows& center)
    {
        float sum = 0;
        int count = 0, last = -1, first = -1;
        for (int y = height - 1; y >= target_row; --y)
        {
            if (center[y] < 0) continue;
            if (last >= 0 && (last - y > 2 || std::abs(center[last] - center[y]) > 4))
            {
                count = 0;
                sum = 0;
            }
            if (count == 0) first = y;
            last = y;
            sum += center[y];
            if (++count == 3) return {sum / count, float(first)};
        }
        return {};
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
            confirm(s.sharp(), Stage::Ring);
            break;
        case Stage::Ring:
            confirm_exit(s.exit_visible(right), Stage::Exit);
            break;
        case Stage::Exit:
            confirm_exit(s.paired >= 10 && !s.opening(), Stage::Road);
            break;
        }
    }

public:
    bool active() const { return stage_ != Stage::Road; }

    // 进入左支路后整圈沿用 R1 左舵，OUT 当帧解除。
    int minimum_left() const
    {
        if (stage_ == Stage::Enter) return CAR_IN_MIN_LEFT;
        if (stage_ == Stage::Ring) return CAR_R1_MIN_LEFT;
        return 0;
    }

    const char* label() const
    {
        static constexpr const char* labels[] = {"ROAD", "PRE", "RDY", "IN", "R1", "OUT"};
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
        const Shape shape(path, stage_ == Stage::Ring || stage_ == Stage::Exit);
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
        else if (stage_ == Stage::Ring && shape.sharp())
        {
            const Point outer = select_target(path.right.offset);
            if (outer.valid() && outer.x < axis) path.center = path.right.offset;
        }
        // 入环近处没有稳定线段时，退回原来的动态前瞻。
        if (stage_ == Stage::Enter)
        {
            path.target = entry_target(path.center);
            if (path.target.valid()) return;
        }
        path.target = select_target(path.center);
    }
};
}
