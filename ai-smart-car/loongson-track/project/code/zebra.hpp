#pragma once

#include <array>
#include <cstdint>
#include "track.hpp"

class Zebra
{
public:
    // 在八邻域原地修改二值图之前检测，返回最靠近车的条纹行，-1 表示未检出。
    int detect(const std::uint8_t* gray, const std::uint8_t* binary) const;
    void update(int stripe_row, const TrackResult& track);
    void remember(int angle);
    bool holding() const { return hold_; }
    int angle() const { return angle_; }
    const char* label() const;

private:
    std::array<int, 5> history_{};
    int count_ = 0;
    int seen_ = 0;
    int clear_ = 0;
    bool hold_ = false;
    bool passed_near_ = false;
    int angle_ = CAR_SERVO_CENTER;
};
