#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <thread>

#include "speed_pid.hpp"

class ServoFollow;

class MotorRun
{
public:
    ~MotorRun();

    static unsigned int configured_duty_percent();
    bool start(const ServoFollow& steering, int speed_target = 0, int reverse_target = 0);
    int bench_reverse();
    bool has_encoders() const { return encoders_ready_; }
    int left_count() const { return counts_[0]; }
    int right_count() const { return counts_[1]; }
    int left_pwm() const { return pwm_output_[0]; }
    int right_pwm() const { return pwm_output_[1]; }
    void update(bool drive_allowed);
    bool moving() const { return moving_; }
    bool healthy() const { return !failed_; }

private:
    struct Channel
    {
        int pwm_fd = -1;
        int low_fd = -1;
        int encoder_fd = -1;
        std::uint16_t duty_max = 0;
        std::uint16_t drive_duty = 0;
        std::uint16_t previous_count = 0;
        SpeedPid pid;
        bool reversed = false;
        int count = 0;
        float filtered_count = 0.0f;
    };

    void run(const ServoFollow& steering);
    bool lock_motors();
    bool initialize_outputs();
    static bool write_pwm(const Channel& channel, int permille);
    bool select_reverse(Channel& channel, bool reverse);
    bool set_drive(bool enabled);
    bool start_encoders();
    bool sample_encoders();
    void reset_speed_pid();
    bool set_closed_loop(float turn_ratio);

    std::array<Channel, 2> channels_{};
    int key_fd_ = -1;
    int lock_fd_ = -1;
    int speed_target_ = 0;
    int reverse_target_ = 0;
    std::array<std::atomic<int>, 2> counts_{};
    std::array<std::atomic<int>, 2> pwm_output_{};
    std::chrono::steady_clock::time_point last_encoder_sample_{};
    std::atomic<bool> encoders_ready_{false};
    bool drive_allowed_ = false;
    std::chrono::steady_clock::time_point last_frame_{};
    std::mutex track_mutex_;
    std::thread worker_;
    std::atomic<bool> running_{false};
    std::atomic<bool> moving_{false};
    std::atomic<bool> failed_{false};
};
