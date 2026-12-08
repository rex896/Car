#include "servo_follow.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fcntl.h>
#include <fstream>
#include <string>
#include <unistd.h>

namespace
{
// 舵机接龙芯 PWM2，测试脚本在联动开始前临时设成旧车用过的 50 Hz。
constexpr char pwm_path[] = "/sys/devices/platform/soc/1611b020.pwm/pwm/pwmchip2/pwm0";
constexpr auto frame_timeout = std::chrono::milliseconds(300); // 超过这段时间没有新帧就回中。
constexpr auto output_interval = std::chrono::milliseconds(20); // 舵机更新周期。
constexpr float kd = 0.02f; // 偏差变化率（像素/秒）乘此值，得到舵机指令增量。默认关闭 D 项。
constexpr float angle_per_pixel = 0.3f;  // 中线每偏 1 像素，对应 0.35 个舵机指令单位。
constexpr float max_test_angle = 10.0f;    // 相对中值 88 的最大偏转，左右限位按此值计算。

std::string pwm_setting(const char* name)
{
    std::ifstream input(std::string(pwm_path) + '/' + name);
    std::string value;
    input >> value;
    return value;
}
}

ServoFollow::~ServoFollow()
{
    running_ = false;
    if (worker_.joinable())
    {
        worker_.join();
    }
    if (duty_fd_ >= 0)
    {
        close(duty_fd_);
    }
}

bool ServoFollow::start()
{
    if (access("/tmp/rex-servo-test.lock", F_OK) != 0 ||
        pwm_setting("period") != "20000000" || pwm_setting("enable") != "1" ||
        pwm_setting("polarity") != "inversed")
    {
        return false;
    }

    const std::string duty_path = std::string(pwm_path) + "/duty_cycle";
    duty_fd_ = open(duty_path.c_str(), O_WRONLY | O_CLOEXEC);
    if (duty_fd_ < 0 || !write_angle(center))
    {
        return false;
    }
    applied_angle_ = center;
    running_ = true;
    worker_ = std::thread(&ServoFollow::run, this);
    return true;
}

int ServoFollow::update(const TrackResult& track)
{
    std::lock_guard<std::mutex> lock(target_mutex_);
    const auto now = std::chrono::steady_clock::now();
    const auto frame_interval = now - last_frame_;
    if (track.valid)
    {
        float error_rate = 0.0f;
        // 只用连续有效帧计算变化率，避免首帧或恢复循迹时产生突跳。
        if (have_previous_error_ && frame_interval > std::chrono::steady_clock::duration::zero() &&
            frame_interval < frame_timeout)
        {
            const float dt_seconds = std::chrono::duration<float>(frame_interval).count();
            error_rate = (track.error_px - previous_error_px_) / dt_seconds;
        }
        previous_error_px_ = track.error_px;
        have_previous_error_ = true;

        // 正偏差表示赛道在右侧。实车右转使用小于 88 的指令。
        const float correction = std::clamp(angle_per_pixel * track.error_px + kd * error_rate,
                                            -max_test_angle, max_test_angle);
        target_ = center - static_cast<int>(std::lround(correction));
    }
    else
    {
        have_previous_error_ = false;
        if (frame_interval >= frame_timeout)
        {
            // 断流时已经回中，重新收到无边线的画面也不能拿回旧舵角。
            target_ = center;
        }
    }
    // 有新图但丢线时，只刷新采图时间，保留上一次有效的舵角。
    last_frame_ = now;
    return target_;
}

void ServoFollow::camera_lost()
{
    std::lock_guard<std::mutex> lock(target_mutex_);
    have_previous_error_ = false;
    target_ = center;
    last_frame_ = {};
}

float ServoFollow::turn_ratio() const
{
    // 电机线程读取已写入 PWM 的舵角；正值表示左转，满舵为 1 或 -1。
    return std::clamp((applied_angle_.load() - center) / max_test_angle, -1.0f, 1.0f);
}

bool ServoFollow::write_angle(int angle)
{
    const int pulse_ns = 500000 + (angle * 1000000 + 45) / 90;
    char value[16];
    const int size = std::snprintf(value, sizeof(value), "%d\n", pulse_ns);
    return lseek(duty_fd_, 0, SEEK_SET) >= 0 && write(duty_fd_, value, size) == size;
}

void ServoFollow::run()
{
    while (running_)
    {
        int next;
        {
            std::lock_guard<std::mutex> lock(target_mutex_);
            const auto age = std::chrono::steady_clock::now() - last_frame_;
            // 视觉线程卡在采图或显示时，也按超时回中。
            next = age < frame_timeout ? target_ : center;
        }
        if (next != applied_angle_)
        {
            if (!write_angle(next))
            {
                failed_ = true;
                break;
            }
            applied_angle_ = next;
        }
        std::this_thread::sleep_for(output_interval);
    }
    if (write_angle(center))
    {
        applied_angle_ = center;
    }
    else
    {
        failed_ = true;
    }
}
