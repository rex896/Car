#pragma once

#include <atomic>    // 主循环 / 10ms 线程之间传 turn_ratio、状态
#include <chrono>    // 编码器采样间隔
#include <cstdint>   // uint16_t
#include <thread>    // 速度环线程（对齐旧车 10ms）

#include "car_config.h"
#include "speed_pid.hpp"

/*
 * ========== 模块：Drive（电机闭环，对齐旧车节奏）==========
 * 主循环：update 提交转向比例，斑马线只影响循迹选线。
 * 后台线程：每 10ms 做 KEY2 / 采编码 / PI / 写 PWM（和旧 motor_run 一样）。
 */
class Pedestrian;

class Drive
{
public:
    Drive() = default;
    ~Drive();

    // speed_target：每约 10ms 编码器计数
    // reverse_inner：满舵内轮目标；0=减速到停
    bool start(int speed_target = CAR_SPEED_TARGET_DEFAULT, int reverse_inner = 0,
               const Pedestrian* pedestrian = nullptr,
               const std::atomic<bool>* stop_requested = nullptr);
    void stop();  // 停线程 → 停车 → 关文件

    // 速度环每周期读取一次，行人等待和 K2 停车优先。
    void update(float turn_ratio);

    bool active() const { return running_.load(); }
    bool moving() const { return moving_.load(); }
    bool waiting() const { return waiting_.load(); }  // K2 已启用，正在等行人离开
    int left_count() const { return counts_[0].load(); }
    int right_count() const { return counts_[1].load(); }
    int left_pwm() const { return pwm_out_[0].load(); }   // 千分制，负=反转
    int right_pwm() const { return pwm_out_[1].load(); }

private:
    struct Channel
    {
        int pwm_fd = -1;
        int low_fd = -1;
        int encoder_fd = -1;
        std::uint16_t duty_max = 0;
        std::uint16_t previous_count = 0;
        SpeedPid pid;
        bool reversed = false;
        int count = 0;
        float filtered_count = 0.0f;
    };

    bool lock_motors();
    bool open_outputs();
    bool open_encoders();
    bool write_pwm(Channel& ch, int permille);
    bool select_reverse(Channel& ch, bool reverse);
    bool set_drive_open(bool enabled);
    bool sample_encoders();
    void reset_pids();
    bool apply_closed_loop(float turn_ratio);  // 旧车同款差速
    void release_all();
    void worker_loop();  // 10ms：KEY2 + 编码 + PI

    const Pedestrian* pedestrian_ = nullptr;  // 生命周期覆盖电机线程
    // V4 退出信号由速度线程同时检查，摄像头阻塞时仍能清零 PWM。
    const std::atomic<bool>* stop_requested_ = nullptr;
    Channel channels_[2];
    int key_fd_ = -1;
    int lock_fd_ = -1;
    int speed_target_ = 0;
    int reverse_inner_ = 0;

    // KEY2 消抖（只在 worker 里用）
    bool key_stable_pressed_ = true;
    bool key_prev_sample_ = true;
    int key_samples_ = 0;

    std::chrono::steady_clock::time_point last_encoder_sample_{};

    std::thread worker_;
    std::atomic<bool> running_{false};
    std::atomic<bool> moving_{false};
    std::atomic<bool> waiting_{false};
    std::atomic<float> turn_ratio_{0.0f};  // 主循环写，worker 读
    std::atomic<int> counts_[2];           // 左右速度（显示用）
    std::atomic<int> pwm_out_[2];          // 左右 PWM 千分制（显示用）
};
