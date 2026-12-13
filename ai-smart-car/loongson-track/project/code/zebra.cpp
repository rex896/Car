#include "zebra.hpp"

#include <algorithm>

namespace
{
// 检查横向白黑白条纹。黑条左右各要有两列白，避免细噪点、路沿和大片背景凑数。
bool striped_row(const std::uint8_t* gray, const std::uint8_t* binary)
{
    int stripes = 0;
    int first = -1;
    for (int x = 2; x < CAR_IMG_W - 1; )
    {
        if (binary[x])
        {
            ++x;
            continue;
        }
        const int start = x;
        while (x < CAR_IMG_W && !binary[x]) ++x;
        if (x >= CAR_IMG_W - 1) break;
        if (x - start < 2 || x - start > CAR_IMG_W / 6 ||
            !binary[start - 1] || !binary[start - 2] || !binary[x + 1])
            continue;

        // 用两侧亮度复核黑条，排除自适应阈值产生的浅灰纹。
        const int dark = gray[(start + x - 1) / 2];
        if (std::min(gray[start - 2], gray[x + 1]) < dark + 20) continue;
        if (first < 0) first = start;
        ++stripes;
        if (stripes >= CAR_ZEBRA_STRIPES && first < CAR_IMG_W / 2 && x > CAR_IMG_W / 2)
            return true;
    }
    return false;
}
}

int Zebra::detect(const std::uint8_t* gray, const std::uint8_t* binary) const
{
    int streak = 0;
    for (int y = CAR_IMG_H - 2; y >= CAR_IMG_H / 4; --y)
    {
        const int offset = y * CAR_IMG_W;
        streak = striped_row(gray + offset, binary + offset) ? streak + 1 : 0;
        if (streak >= CAR_ZEBRA_ROWS) return y + streak - 1;
    }
    return -1;
}

void Zebra::remember(int angle)
{
    for (int i = std::min(count_, 4); i > 0; --i) history_[i] = history_[i - 1];
    history_[0] = angle;
    if (count_ < 5) ++count_;
}

void Zebra::update(int stripe_row, const TrackResult& track)
{
    if (stripe_row >= 0)
    {
        clear_ = 0;
        if (seen_ < 2) ++seen_;
        // 条纹刚进入转向区就保护本帧，避免先把错误中线送给舵机。
        if (!hold_ && stripe_row >= CAR_IMG_H * CAR_TRACK_NEAR_PCT / 100 + 1)
        {
            auto samples = history_;
            std::sort(samples.begin(), samples.begin() + count_);
            const int median = count_ ? samples[count_ / 2] : CAR_SERVO_CENTER;
            angle_ = std::clamp(median, CAR_SERVO_CENTER - 2, CAR_SERVO_CENTER + 2);
            hold_ = true;
        }
        if (stripe_row >= CAR_ZEBRA_NEAR_ROW) passed_near_ = true;
        return;
    }

    if (!hold_ || seen_ < 2)
    {
        // 远处候选消失或只有一帧误检，取消本次候选。
        seen_ = 0;
        hold_ = passed_near_ = false;
        return;
    }

    // 到过近端后等主路双边重新接稳。提前消失也要允许取消误报。
    const int pairs = track.valid_rows - track.single_rows;
    // 出口紧接弯道时可能只剩单边。多等一轮再交回原循迹及丢线处理，避免一直锁舵。
    const int required = passed_near_ && pairs < CAR_MIN_PATH_ROWS
        ? 2 * CAR_ZEBRA_CLEAR_FRAMES : CAR_ZEBRA_CLEAR_FRAMES;
    if (++clear_ >= required)
    {
        hold_ = passed_near_ = false;
        seen_ = clear_ = count_ = 0;
    }
}

const char* Zebra::label() const
{
    if (clear_) return "RECOVER";
    if (hold_ && seen_ >= 2) return "PASS";
    return "ZEBRA";
}
