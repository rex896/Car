#pragma once

#include "ipm_lines.hpp"
#include <optional>

namespace ipm
{
// Crosswalk 左环：顺向驶过第一个开口，沿岛内沿左转；绕回交汇处靠右边出环。
// 视觉判据只读俯视图实测边线，行号越小越远。IMU 从 IN 起累计左转角（度）。
class Roundabout
{
    static constexpr int entry_row = 44;    // IN 从图底搜到第 44 行，独立于普通循迹前瞻
    static constexpr int confirm_frames = 3; // 连续帧确认，防止单帧丢边切换
    static constexpr int extra_width = 7;    // 开口比直道多出的宽度（像素）
    static constexpr int straight_rows = 24; // 拟合右直边所需的支持行数
    static constexpr int wide_rows = 5;      // 确认左侧开口所需加宽行数
    static constexpr int straight_span = 8;  // 右边线远近横向差上限（像素）

    // 本图只有左环。整圈保持 R1，重新看到出口后直接切换到 OUT。
    enum class Stage { Road, Approach, Ready, Enter, Ring, Exit };
    Stage stage_ = Stage::Road;
    int streak_ = 0;
    static_assert(0 < CAR_EXIT_SEARCH_DEG && CAR_EXIT_SEARCH_DEG < CAR_EXIT_ALIGN_DEG &&
                  CAR_EXIT_ALIGN_DEG <= 360, "出环角度应满足 0 < 搜索角 < 对正角 ≤ 360");
    std::optional<double> entry_yaw_;
    std::optional<double> turn_;
    bool align_ = false;
    bool passed_opening_ = false;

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
        // 去掉环内分段后，环背缓弯也可能看似主路。右直边要能延伸到更远的区域。
        bool exit_visible(const Rows& right) const
        {
            if (sharp() || !main_road() || (wide < wide_rows && paired >= 6)) return false;
            // 右边线拟合用第 15～66 行，再用第 3～14 行的实测点独立验证。
            int far_hits = 0;
            for (int y = 3; y < 15; ++y)
            {
                if (right[y] >= 0 && std::abs(right[y] - rail(y)) <= 1.f) ++far_hits;
            }
            return far_hits >= 3;
        }

        bool sharp() const { return bend >= 4 && paired < 6; }
    };

    void confirm(bool seen, Stage next, int required = confirm_frames)
    {
        streak_ = seen ? streak_ + 1 : 0;
        if (streak_ >= required)
        {
            stage_ = next;
            streak_ = 0;
        }
    }

    // IN 从下往上取车头附近 3 个稳定点，允许投影后缺一行。
    static Point entry_target(const Rows& center)
    {
        float sum = 0;
        int count = 0, last = -1, first = -1;
        for (int y = height - 1; y >= entry_row; --y)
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
            if (!turn_)
            {
                confirm(s.exit_visible(right), Stage::Exit);
                break;
            }
            // 转角先排除环背误判。接近出口后用右直边和路宽判断，省去最远端的逐点匹配。
            if (*turn_ >= CAR_EXIT_ALIGN_DEG)
            {
                stage_ = Stage::Exit;
                streak_ = 0;
            }
            else
            {
                const bool opening = s.main_road() && (s.wide >= wide_rows || s.paired < 6);
                confirm(*turn_ >= CAR_EXIT_SEARCH_DEG && opening, Stage::Exit);
            }
            break;
        case Stage::Exit:
        {
            // 转角先到时，开口可能还在远处。等看到再通过，避免把同一路口识别两次。
            if (s.opening() || s.paired < 6) passed_opening_ = true;
            const bool clear = s.paired >= 12 && !s.opening();
            // 若开口整段漏检，车头已对正且双边稳定约十余帧也可交还普通循迹。
            const bool unseen = turn_ && !passed_opening_;
            const bool aligned = !unseen || (*turn_ >= 355 && s.main_road());
            confirm(clear && aligned, Stage::Road, unseen ? 4 * confirm_frames : confirm_frames);
            break;
        }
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

    std::optional<double> turn_degrees() const { return turn_; }

    // 视觉暂时找不到出环直边时，以进环朝向为目标做小幅纠偏。
    std::optional<int> alignment_angle() const
    {
        if (!align_ || !turn_) return std::nullopt;
        const int correction = static_cast<int>(std::lround((360.0 - *turn_) * 0.25));
        return CAR_SERVO_CENTER + std::clamp(correction, -4, 4);
    }

    void update(Preview& path, bool zebra, std::optional<double> yaw = std::nullopt)
    {
        if (yaw && !std::isfinite(*yaw)) yaw.reset();
        if (entry_yaw_)
        {
            // 缺样后本圈放弃积分。反向累计过大说明安装方向或转向异常。
            if (!yaw || *yaw - *entry_yaw_ < -20)
            {
                entry_yaw_.reset();
                turn_.reset();
                streak_ = 0;
            }
            else turn_ = *yaw - *entry_yaw_;
        }
        align_ = false;
        const bool release = stage_ == Stage::Ring && turn_ && *turn_ >= CAR_EXIT_ALIGN_DEG;
        if (zebra && !release)
        {
            // 本图斑马线均在环外。条纹期间暂停确认，避免行人和黑条触发入口。
            streak_ = 0;
            return;
        }
        const Shape shape(path);
        const Stage previous = stage_;
        advance(shape, path.right.edge);
        if (previous == Stage::Ready && stage_ == Stage::Enter && yaw)
        {
            entry_yaw_ = yaw;
            turn_ = 0;
        }
        if (stage_ == Stage::Road)
        {
            entry_yaw_.reset();
            turn_.reset();
            return;
        }
        if (previous == Stage::Ring && stage_ == Stage::Exit)
            passed_opening_ = shape.opening() || shape.paired < 6;
        align_ = stage_ == Stage::Exit && turn_ && !shape.main_road() && !zebra;

        if ((stage_ == Stage::Approach || stage_ == Stage::Ready || stage_ == Stage::Exit)
            && shape.main_road())
        {
            // 首个开口以及绕回后的出口均沿主路。只在实测直边覆盖范围内补线。
            path.center.fill(-1);
            for (int y = 17; y <= 64; ++y) path.center[y] = shape.rail(y) - half_width;
        }
        else if (stage_ == Stage::Enter)
        {
            const Point inner = select_target<entry_row>(path.left.offset);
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
            if (!path.target.valid()) path.target = select_target<entry_row>(path.center);
            return;
        }
        path.target = select_target(path.center);
    }
};
}
