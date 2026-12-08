#include "motor_run.hpp"
#include "servo_follow.hpp"

#include <algorithm>
#include <cerrno>
#include <csignal>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <functional>
#include <limits>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>

#include "zf_driver_encoder.hpp"
#include "zf_driver_pwm.hpp"

namespace
{
// 点动和巡线共用这把锁，避免两份程序同时写同一组电机输出。
constexpr char motor_lock[] = "/tmp/rex-hip4082-motor.lock";
constexpr char run_key[] = "/dev/zf_gpio_key_2";   // 实车按键松开为高电平，按下为低电平。
constexpr unsigned int duty_percent = 40; // 开环 PWM 百分比；闭环也以此限制最大输出。
constexpr int debounce_samples = 3;              // 连续 3 个周期确认按键状态，约 30 ms。
constexpr auto poll_interval = std::chrono::milliseconds(10); // 按键、编码器和速度环共用的采样周期。
constexpr auto frame_timeout = std::chrono::milliseconds(300); // 超过这段时间没有新的可用帧就停止驱动。

static_assert(std::atomic<bool>::is_always_lock_free);
std::atomic<bool> motor_stop_requested{false};

void request_motor_stop(int)
{
    motor_stop_requested = 1;
}

bool register_motor_stop_signals()
{
    struct sigaction action = {};
    action.sa_handler = request_motor_stop;
    sigemptyset(&action.sa_mask);
    motor_stop_requested = 0;
    const int signals[] = {SIGINT, SIGTERM, SIGHUP};
    for (const int signal_number : signals)
    {
        if (sigaction(signal_number, &action, nullptr) < 0)
        {
            std::perror("注册电机停机信号");
            return false;
        }
    }
    return true;
}

int open_device(const char* path, int flags)
{
    const int fd = open(path, flags | O_CLOEXEC);
    if (fd < 0)
    {
        return -1;
    }
    struct stat info = {};
    if (fstat(fd, &info) < 0 || !S_ISCHR(info.st_mode))
    {
        close(fd);
        return -1;
    }
    return fd;
}

bool write_device(int fd, const void* data, std::size_t size)
{
    if (fd < 0)
    {
        return false;
    }
    ssize_t written;
    do
    {
        written = write(fd, data, size);
    } while (written < 0 && errno == EINTR);
    return written == static_cast<ssize_t>(size);
}

void close_device(int fd)
{
    if (fd >= 0)
    {
        close(fd);
    }
}
}

MotorRun::~MotorRun()
{
    running_ = false;
    if (worker_.joinable())
    {
        worker_.join();
    }
    for (const auto& channel : channels_)
    {
        close_device(channel.pwm_fd);
        close_device(channel.low_fd);
        close_device(channel.encoder_fd);
    }
    close_device(key_fd_);
    close_device(lock_fd_);
}

bool MotorRun::lock_motors()
{
    // 架空测试、巡线和点动使用同一把锁。
    lock_fd_ = open(motor_lock, O_RDWR | O_CREAT | O_CLOEXEC | O_NOFOLLOW, 0600);
    return lock_fd_ >= 0 && flock(lock_fd_, LOCK_EX | LOCK_NB) == 0;
}

bool MotorRun::initialize_outputs()
{
    const char* low_paths[] = {ZF_GPIO_MOTOR_1, ZF_GPIO_MOTOR_2};
    const char* pwm_paths[] = {ZF_PWM_MOTOR_1, ZF_PWM_MOTOR_2};
    bool ready = true;
    for (std::size_t i = 0; i < channels_.size(); ++i)
    {
        auto& channel = channels_[i];
        channel.low_fd = open_device(low_paths[i], O_RDWR);
        channel.pwm_fd = open_device(pwm_paths[i], O_RDWR);
        // HIP4082 的两路 B 固定低电平，PWM 仅从 A 输出。
        const char low = '0';
        ready = write_device(channel.low_fd, &low, sizeof(low)) && ready;
    }
    if (!set_drive(false) || !ready)
    {
        return false;
    }
    for (auto& channel : channels_)
    {
        pwm_info info = {};
        if (read(channel.pwm_fd, &info, sizeof(info)) != static_cast<ssize_t>(sizeof(info)) ||
            info.freq == 0 || info.duty_max < 100 / duty_percent ||
            info.duty_max > std::numeric_limits<std::uint16_t>::max())
        {
            return false;
        }
        channel.duty_max = static_cast<std::uint16_t>(info.duty_max);
        channel.drive_duty = static_cast<std::uint16_t>(info.duty_max * duty_percent / 100);
    }
    return true;
}

bool MotorRun::start(const ServoFollow& steering, int speed_target, int reverse_target)
{
    speed_target_ = speed_target;
    reverse_target_ = reverse_target;
    if (reverse_target_ > 0 && !register_motor_stop_signals())
    {
        return false;
    }
    if (!lock_motors())
    {
        return false;
    }
    key_fd_ = open_device(run_key, O_RDONLY);
    if (key_fd_ < 0)
    {
        return false;
    }

    encoders_ready_ = start_encoders();
    if (speed_target_ > 0 && !encoders_ready_)
    {
        std::fputs("速度闭环需要两路正交编码器。\n", stderr);
        return false;
    }

    if (!initialize_outputs())
    {
        return false;
    }
    running_ = true;
    worker_ = std::thread(&MotorRun::run, this, std::cref(steering));
    return true;
}

int MotorRun::bench_reverse()
{
    constexpr int left_target = 150;           // 左轮目标，每约 10 ms 的正向编码器计数。
    constexpr int right_target = -100;          // 右轮目标，负数表示倒转。
    constexpr int reverse_limit = 150;          // 右路实际反向占空比最多 8%，千分制。
    constexpr int full_duty = 1000;
    constexpr auto test_time = std::chrono::seconds(2);
    const char low = '0';
    const char high = '1';

    if (!register_motor_stop_signals())
    {
        return 1;
    }

    if (!lock_motors() || !start_encoders() || !initialize_outputs())
    {
        std::fputs("架空测试初始化失败，请检查电机占用、PWM 和编码器设备。\n", stderr);
        return 1;
    }

    auto& left = channels_[0];
    auto& right = channels_[1];
    const auto pwm = [](Channel& channel, int permille) {
        const auto value = static_cast<std::uint16_t>(channel.duty_max * permille / 1000);
        return write_device(channel.pwm_fd, &value, sizeof(value));
    };

    // HIP4082 V2.0 的同电平输入为零驱动。B 高时，A 的低电平时间为反向驱动时间。
    // 换向和收尾先让 A 到高电平，再切 B；避免 B 高时将 A 直接写成 0。
    bool right_b_touched = false;
    bool ok = true;
    if (!motor_stop_requested)
    {
        ok = pwm(right, full_duty);
        if (ok && !motor_stop_requested)
        {
            right_b_touched = true;
            ok = write_device(right.low_fd, &high, sizeof(high));
        }
    }

    const auto start_time = std::chrono::steady_clock::now();
    const auto deadline = start_time + test_time;
    auto next_log = start_time;
    const int forward_limit = static_cast<int>(duty_percent * 10);
    while (ok && right_b_touched && !motor_stop_requested &&
           std::chrono::steady_clock::now() < deadline)
    {
        if (!sample_encoders())
        {
            ok = false;
            break;
        }
        const int left_effort = left.pid.update(left_target, left.count, forward_limit);
        // 右轮速度已经统一为前进为正；取反后用正值 PI 比较反向速度。
        const int right_effort = right.pid.update(-right_target, -right.count, reverse_limit);
        ok = pwm(left, left_effort) && pwm(right, full_duty - right_effort);

        const auto now = std::chrono::steady_clock::now();
        if (now >= next_log)
        {
            std::printf("目标 %d/%d，VL:%d VR:%d，实际驱动 %.1f%%/%.1f%%\n",
                        left_target, right_target, left.count, right.count,
                        left_effort / 10.0, -right_effort / 10.0);
            std::fflush(stdout);
            next_log = now + std::chrono::milliseconds(200);
        }
        std::this_thread::sleep_until(std::min(now + poll_interval, deadline));
    }

    if (!pwm(left, 0))
    {
        ok = false;
    }
    if (right_b_touched)
    {
        if (!pwm(right, full_duty))
        {
            ok = false;
        }
        if (!write_device(right.low_fd, &low, sizeof(low)))
        {
            // 当前逐飞 GPIO 驱动在关闭句柄时会将输出拉低。
            close_device(right.low_fd);
            right.low_fd = -1;
            ok = false;
        }
    }
    if (!pwm(right, 0))
    {
        ok = false;
    }
    if (!ok)
    {
        std::fputs("架空测试中断，请检查输出及编码器。\n", stderr);
        return 1;
    }
    std::puts("架空测试结束，输出已归零。");
    return 0;
}

unsigned int MotorRun::configured_duty_percent()
{
    return duty_percent;
}

void MotorRun::update(bool drive_allowed)
{
    std::lock_guard<std::mutex> lock(track_mutex_);
    drive_allowed_ = drive_allowed;
    last_frame_ = std::chrono::steady_clock::now();
}

bool MotorRun::write_pwm(const Channel& channel, int permille)
{
    const auto duty = static_cast<std::uint16_t>(channel.duty_max * permille / 1000);
    return write_device(channel.pwm_fd, &duty, sizeof(duty));
}

bool MotorRun::select_reverse(Channel& channel, bool reverse)
{
    // HIP4082 V2.0 在 A/B 同为高时无驱动。先把 A 置高，再切换 B。
    if (!write_pwm(channel, 1000))
    {
        return false;
    }
    if (reverse)
    {
        // 写 B 失败时仍按 B 可能已置高来清理。
        channel.reversed = true;
    }
    const char level = reverse ? '1' : '0';
    if (!write_device(channel.low_fd, &level, sizeof(level)))
    {
        return false;
    }
    channel.reversed = reverse;
    return true;
}

bool MotorRun::set_drive(bool enabled)
{
    bool success = true;
    for (std::size_t i = 0; i < channels_.size(); ++i)
    {
        auto& channel = channels_[i];
        if (!enabled && channel.reversed && !select_reverse(channel, false))
        {
            if (channel.reversed)
            {
                // 逐飞 GPIO 驱动关闭句柄时拉低 B，之后再清 A。
                close_device(channel.low_fd);
                channel.low_fd = -1;
                channel.reversed = false;
            }
            success = false;
        }
        const std::uint16_t duty = enabled ? channel.drive_duty : 0;
        if (!write_device(channel.pwm_fd, &duty, sizeof(duty)))
        {
            if (enabled)
            {
                return false;
            }
            success = false;
        }
        else
        {
            pwm_output_[i] = enabled ? duty_percent * 10 : 0;
        }
    }
    return success;
}

bool MotorRun::start_encoders()
{
    const char* paths[] = {ZF_ENCODER_QUAD_1, ZF_ENCODER_QUAD_2};
    for (std::size_t i = 0; i < channels_.size(); ++i)
    {
        auto& channel = channels_[i];
        channel.encoder_fd = open_device(paths[i], O_RDONLY);
        if (channel.encoder_fd < 0 ||
            read(channel.encoder_fd, &channel.previous_count, sizeof(channel.previous_count)) !=
                static_cast<ssize_t>(sizeof(channel.previous_count)))
        {
            return false;
        }
    }
    last_encoder_sample_ = std::chrono::steady_clock::now();
    return true;
}

bool MotorRun::sample_encoders()
{
    // 龙芯车实测左轮向前计数为正、右轮为负，统一换算成前进为正。
    const int forward_sign[] = {1, -1};
    const auto now = std::chrono::steady_clock::now();
    const float elapsed_ms = std::chrono::duration<float, std::milli>(now - last_encoder_sample_).count();
    last_encoder_sample_ = now;
    for (std::size_t i = 0; i < channels_.size(); ++i)
    {
        auto& channel = channels_[i];
        std::uint16_t raw = 0;
        if (read(channel.encoder_fd, &raw, sizeof(raw)) != static_cast<ssize_t>(sizeof(raw)))
        {
            return false;
        }
        const int pulses = encoder_delta(channel.previous_count, raw, forward_sign[i]);
        channel.previous_count = raw;
        channel.filtered_count = smooth_encoder_count(channel.filtered_count, pulses, elapsed_ms);
        channel.count = static_cast<int>(std::lround(channel.filtered_count));
        counts_[i] = channel.count;
    }
    return true;
}

void MotorRun::reset_speed_pid()
{
    for (auto& channel : channels_)
    {
        channel.pid.reset();
    }
}

bool MotorRun::set_closed_loop(float turn_ratio)
{
    // 外轮维持设定速度，满舵时内轮到 -reverse_target_，默认降到零。
    const int inner_target = static_cast<int>(std::lround(
        speed_target_ - (speed_target_ + reverse_target_) * std::abs(turn_ratio)));
    const std::array<int, 2> targets{
        turn_ratio > 0.0f ? inner_target : speed_target_,
        turn_ratio < 0.0f ? inner_target : speed_target_
    };

    const int limit = static_cast<int>(duty_percent * 10);
    constexpr int reverse_pwm_limit = 150; // 反向有效占空比上限 15%，千分制。
    for (std::size_t i = 0; i < channels_.size(); ++i)
    {
        auto& channel = channels_[i];
        const int target = targets[i];
        const bool reverse = target == 0 ? channel.reversed : target < 0;
        const bool change_direction = reverse != channel.reversed;
        const int previous = channel.pid.output();
        if (change_direction && previous != 0)
        {
            // 先停止当前方向的驱动，下一轮再切 B。
            channel.pid.reset();
            if (!write_pwm(channel, channel.reversed ? 1000 : 0))
            {
                return false;
            }
            pwm_output_[i] = 0;
            continue;
        }

        int effort = 0;
        if (target == 0)
        {
            channel.pid.reset();
        }
        else
        {
            effort = channel.pid.update(std::abs(target), reverse ? -channel.count : channel.count,
                                        reverse ? std::min(limit, reverse_pwm_limit) : limit);
        }
        if (change_direction && !select_reverse(channel, reverse))
        {
            return false;
        }
        if ((change_direction || effort != previous) &&
            !write_pwm(channel, reverse ? 1000 - effort : effort))
        {
            return false;
        }
        pwm_output_[i] = reverse ? -effort : effort;
    }
    return true;
}

void MotorRun::run(const ServoFollow& steering)
{
    // 上电视为按键已按住，先稳定松手，才接受下一次按下。
    bool stable_pressed = true;
    bool previous_sample = true;
    int samples = 0;
    auto next_tick = std::chrono::steady_clock::now();
    while (running_ && (reverse_target_ == 0 || !motor_stop_requested))
    {
        std::uint8_t level = 255;
        // 逐飞 GPIO 读函数成功时把原始电平写进缓冲，但当前内核返回 0。
        if (read(key_fd_, &level, sizeof(level)) < 0 || level > 1 || !steering.healthy())
        {
            failed_ = true;
            break;
        }
        const bool pressed = level == 0;
        if (pressed != previous_sample)
        {
            previous_sample = pressed;
            samples = 0;
        }
        if (samples < debounce_samples)
        {
            ++samples;
        }
        const bool toggle = samples == debounce_samples && pressed && !stable_pressed;
        if (samples == debounce_samples)
        {
            stable_pressed = pressed;
        }

        bool can_drive;
        {
            std::lock_guard<std::mutex> lock(track_mutex_);
            can_drive = drive_allowed_ && std::chrono::steady_clock::now() - last_frame_ < frame_timeout;
        }
        if (encoders_ready_ && !sample_encoders())
        {
            encoders_ready_ = false;
            if (speed_target_ > 0)
            {
                std::fputs("编码器读数失败，两路电机停机。\n", stderr);
                failed_ = true;
                break;
            }
        }
        const bool current = moving_;
        const bool next = can_drive && (toggle ? !current : current);
        if (next != current)
        {
            reset_speed_pid();
            if ((!next || speed_target_ == 0) && !set_drive(next))
            {
                failed_ = true;
                break;
            }
            moving_ = next;
        }
        if (next && speed_target_ > 0 && !set_closed_loop(steering.turn_ratio()))
        {
            failed_ = true;
            break;
        }
        next_tick += poll_interval;
        const auto now = std::chrono::steady_clock::now();
        if (next_tick <= now)
        {
            // 调度晚了就从现在重新计时，避免紧接着又取一份极短间隔的计数。
            next_tick = now + poll_interval;
        }
        std::this_thread::sleep_until(next_tick);
    }
    if (!set_drive(false))
    {
        failed_ = true;
    }
    moving_ = false;
    if (reverse_target_ > 0 && motor_stop_requested)
    {
        // 停完电机再退出，外层脚本随后恢复舵机驱动。
        if (failed_)
        {
            std::fputs("反向差速停机时有设备写入失败。\n", stderr);
        }
        std::_Exit(failed_ ? 1 : 0);
    }
}
