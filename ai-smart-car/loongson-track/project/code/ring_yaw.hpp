#pragma once

#include <atomic>
#include <chrono>
#include <mutex>
#include <optional>
#include <thread>

// IMU963RA 平地转角。独立采样，避免摄像头和行人推理改变积分周期。
class RingYaw
{
public:
    ~RingYaw();
    bool start();
    std::optional<double> degrees() const;

private:
    using Clock = std::chrono::steady_clock;
    void sample();

    int gyro_fd_ = -1;
    double bias_ = 0;
    double sign_ = 1;
    std::atomic<bool> running_{false};
    std::thread worker_;
    mutable std::mutex mutex_;
    Clock::time_point updated_{};
    double yaw_ = 0;
};
