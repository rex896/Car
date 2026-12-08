#pragma once

#include <atomic>
#include <chrono>
#include <mutex>
#include <thread>

#include "track_preview.hpp"

class ServoFollow
{
public:
    ~ServoFollow();

    bool start();
    int update(const TrackResult& track);
    void camera_lost();
    float turn_ratio() const;
    bool healthy() const { return !failed_; }

private:
    void run();
    bool write_angle(int angle);

    static constexpr int center = 88;   // 实测前轮回正值，对应约 1.48 ms 脉宽。
    int duty_fd_ = -1;
    int target_ = center;
    std::chrono::steady_clock::time_point last_frame_{};
    float previous_error_px_ = 0.0f;
    bool have_previous_error_ = false;
    std::mutex target_mutex_;
    std::thread worker_;
    std::atomic<int> applied_angle_{center};
    std::atomic<bool> running_{false};
    std::atomic<bool> failed_{false};
};
