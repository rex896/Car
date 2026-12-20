#include "drive.hpp"
#include "pedestrian.hpp"

#include <algorithm>   // std::clamp、std::min、std::abs
#include <cerrno>      // EINTR
#include <cmath>       // std::lround
#include <cstdio>      // printf / fputs
#include <fcntl.h>     // open 标志
#include <limits>      // numeric_limits
#include <sys/file.h>  // flock
#include <sys/stat.h>  // fstat
#include <unistd.h>    // read/write/close

#include "zf_driver_encoder.hpp"
#include "zf_driver_pwm.hpp"

/*
 * drive.cpp —— 电机闭环（速度环按旧车 10ms 线程）
 * 主循环提交差速和斑马线状态；KEY2 / 编码 / PI 在 worker_loop。
 */

namespace
{
constexpr char motor_lock_path[] = "/tmp/rex-hip4082-motor.lock";
constexpr int debounce_samples = 3;              // KEY2 约 30ms 消抖
constexpr int reverse_pwm_limit = 150;           // 反转有效占空比上限 15%
constexpr auto poll_interval = std::chrono::milliseconds(10);  // 旧车同款

int open_chr(const char* path, int flags)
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

bool write_all(int fd, const void* data, std::size_t size)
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

void close_fd(int& fd)
{
    if (fd >= 0)
    {
        close(fd);
        fd = -1;
    }
}
}  // namespace

Drive::~Drive()
{
    stop();
}

bool Drive::lock_motors()
{
    lock_fd_ = open(motor_lock_path,
                    O_RDWR | O_CREAT | O_CLOEXEC | O_NOFOLLOW, 0600);
    return lock_fd_ >= 0 && flock(lock_fd_, LOCK_EX | LOCK_NB) == 0;
}

bool Drive::open_outputs()
{
    const char* low_paths[] = {ZF_GPIO_MOTOR_1, ZF_GPIO_MOTOR_2};
    const char* pwm_paths[] = {ZF_PWM_MOTOR_1, ZF_PWM_MOTOR_2};

    for (int i = 0; i < 2; ++i)
    {
        Channel& ch = channels_[i];
        ch.low_fd = open_chr(low_paths[i], O_RDWR);
        ch.pwm_fd = open_chr(pwm_paths[i], O_RDWR);
        if (ch.low_fd < 0 || ch.pwm_fd < 0)
        {
            std::fputs("打开电机 PWM/GPIO 失败。\n", stderr);
            return false;
        }
        const char low = '0';
        if (!write_all(ch.low_fd, &low, 1))
        {
            return false;
        }
        ch.reversed = false;
    }

    if (!set_drive_open(false))
    {
        return false;
    }

    for (int i = 0; i < 2; ++i)
    {
        Channel& ch = channels_[i];
        pwm_info info = {};
        if (read(ch.pwm_fd, &info, sizeof(info)) !=
                static_cast<ssize_t>(sizeof(info)) ||
            info.freq == 0 ||
            info.duty_max < 100 / CAR_DUTY_PERCENT ||
            info.duty_max > std::numeric_limits<std::uint16_t>::max())
        {
            std::fputs("读电机 PWM 信息失败。\n", stderr);
            return false;
        }
        ch.duty_max = static_cast<std::uint16_t>(info.duty_max);
    }
    return true;
}

bool Drive::open_encoders()
{
    const char* paths[] = {ZF_ENCODER_QUAD_1, ZF_ENCODER_QUAD_2};
    for (int i = 0; i < 2; ++i)
    {
        Channel& ch = channels_[i];
        ch.encoder_fd = open_chr(paths[i], O_RDONLY);
        if (ch.encoder_fd < 0 ||
            read(ch.encoder_fd, &ch.previous_count, sizeof(ch.previous_count)) !=
                static_cast<ssize_t>(sizeof(ch.previous_count)))
        {
            std::fputs("打开/读编码器失败。\n", stderr);
            return false;
        }
        ch.filtered_count = 0.0f;
        ch.count = 0;
        counts_[i].store(0);
    }
    last_encoder_sample_ = std::chrono::steady_clock::now();
    return true;
}

bool Drive::write_pwm(Channel& ch, int permille)
{
    const auto duty =
        static_cast<std::uint16_t>(ch.duty_max * permille / 1000);
    return write_all(ch.pwm_fd, &duty, sizeof(duty));
}

bool Drive::select_reverse(Channel& ch, bool reverse)
{
    // HIP4082：先 A 满，再改 B
    if (!write_pwm(ch, 1000))
    {
        return false;
    }
    if (reverse)
    {
        ch.reversed = true;
    }
    const char level = reverse ? '1' : '0';
    if (!write_all(ch.low_fd, &level, 1))
    {
        return false;
    }
    ch.reversed = reverse;
    return true;
}

bool Drive::set_drive_open(bool enabled)
{
    bool ok = true;
    for (int i = 0; i < 2; ++i)
    {
        Channel& ch = channels_[i];
        if (!enabled && ch.reversed)
        {
            if (!select_reverse(ch, false))
            {
                ok = false;
            }
        }
        const int permille = enabled ? CAR_DUTY_PERCENT * 10 : 0;
        if (!write_pwm(ch, permille))
        {
            ok = false;
        }
        else
        {
            pwm_out_[i].store(enabled ? CAR_DUTY_PERCENT * 10 : 0);
        }
    }
    return ok;
}

bool Drive::sample_encoders()
{
    const int signs[] = {CAR_ENCODER_LEFT_SIGN, CAR_ENCODER_RIGHT_SIGN};
    const auto now = std::chrono::steady_clock::now();
    const float elapsed_ms =
        std::chrono::duration<float, std::milli>(now - last_encoder_sample_).count();
    last_encoder_sample_ = now;

    for (int i = 0; i < 2; ++i)
    {
        Channel& ch = channels_[i];
        std::uint16_t raw = 0;
        if (read(ch.encoder_fd, &raw, sizeof(raw)) !=
            static_cast<ssize_t>(sizeof(raw)))
        {
            return false;
        }
        const int pulses = encoder_delta(ch.previous_count, raw, signs[i]);
        ch.previous_count = raw;
        ch.filtered_count =
            smooth_encoder_count(ch.filtered_count, pulses, elapsed_ms);
        ch.count = static_cast<int>(std::lround(ch.filtered_count));
        counts_[i].store(ch.count);
    }
    return true;
}

void Drive::reset_pids()
{
    channels_[0].pid.reset();
    channels_[1].pid.reset();
}

/*
 * ========== apply_closed_loop ==========
 * 与旧 motor_run::set_closed_loop 同逻辑：
 * 开启差速时外轮取本周期目标，内轮按舵角减速，满舵时到 -reverse_inner_。
 * 小舵角先死区：|ratio|≤CAR_DIFF_DEADZONE → 两轮同速；再线性映射到满差速。
 */
bool Drive::apply_closed_loop(float turn_ratio)
{
    turn_ratio = std::clamp(turn_ratio, -1.0f, 1.0f);
    // #region agent log
    const float raw_ratio = turn_ratio;
    // #endregion
    // 关闭差速时仅清零转向比例，斑马线限速和两轮 PI 继续生效。
    if (!CAR_DIFF_ENABLE) turn_ratio = 0.0f;
    const float deadzone = CAR_DIFF_DEADZONE;
    if (deadzone > 0.0f && deadzone < 1.0f)
    {
        const float abs_ratio = std::abs(turn_ratio);
        if (abs_ratio <= deadzone)
        {
            turn_ratio = 0.0f;  // 直道小摆：不差速
        }
        else
        {
            // (deadzone, 1] → (0, 1]，越过死区后从 0 爬到满差速
            const float scaled = (abs_ratio - deadzone) / (1.0f - deadzone);
            turn_ratio = (turn_ratio > 0.0f) ? scaled : -scaled;
        }
    }
    const float ratio_abs = std::abs(turn_ratio);

    // 两轮共用同一档基准，原目标低于斑马线限速时不提速。
    const int target_speed = zebra_visible_.load()
        ? std::min(speed_target_, CAR_ZEBRA_SPEED) : speed_target_;
    const int inner_target = static_cast<int>(std::lround(
        target_speed - (target_speed + reverse_inner_) * ratio_abs));

    const int targets[2] = {
        turn_ratio > 0.0f ? inner_target : target_speed,
        turn_ratio < 0.0f ? inner_target : target_speed
    };

    // #region agent log
    {
        static int dbg_tick = 0;
        if ((++dbg_tick % 20) == 0)
        {
            if (FILE* f = std::fopen("/tmp/debug-967624.log", "a"))
            {
                std::fprintf(
                    f,
                    "{\"sessionId\":\"967624\",\"runId\":\"turn-pre\",\"hypothesisId\":\"B-C\","
                    "\"location\":\"drive.cpp:apply_closed_loop\",\"message\":\"diff targets\","
                    "\"timestamp\":%lld,\"data\":{\"raw\":%.3f,\"eff\":%.3f,\"inner\":%d,"
                    "\"tL\":%d,\"tR\":%d,\"cL\":%d,\"cR\":%d,\"pL\":%d,\"pR\":%d,"
                    "\"rev_in\":%d,\"dz\":%.2f}}\n",
                    static_cast<long long>(
                        std::chrono::duration_cast<std::chrono::milliseconds>(
                            std::chrono::system_clock::now().time_since_epoch())
                            .count()),
                    raw_ratio, turn_ratio, inner_target, targets[0], targets[1],
                    channels_[0].count, channels_[1].count,
                    pwm_out_[0].load(), pwm_out_[1].load(),
                    reverse_inner_, deadzone);
                std::fclose(f);
            }
        }
    }
    // #endregion

    const int forward_limit = CAR_DUTY_PERCENT * 10;

    for (int i = 0; i < 2; ++i)
    {
        Channel& ch = channels_[i];
        const int target = targets[i];
        const bool reverse = (target == 0) ? ch.reversed : (target < 0);
        const bool change_dir = reverse != ch.reversed;
        const int previous = ch.pid.output();

        if (change_dir && previous != 0)
        {
            ch.pid.reset();
            if (!write_pwm(ch, ch.reversed ? 1000 : 0))
            {
                return false;
            }
            pwm_out_[i].store(0);
            continue;
        }

        int effort = 0;
        if (target == 0)
        {
            ch.pid.reset();
        }
        else
        {
            const int measured = reverse ? -ch.count : ch.count;
            const int limit =
                reverse ? std::min(forward_limit, reverse_pwm_limit)
                        : forward_limit;
            effort = ch.pid.update(std::abs(target), measured, limit);
        }

        if (change_dir && !select_reverse(ch, reverse))
        {
            return false;
        }

        const int permille = reverse ? (1000 - effort) : effort;
        if ((change_dir || effort != previous) && !write_pwm(ch, permille))
        {
            return false;
        }
        pwm_out_[i].store(reverse ? -effort : effort);
    }
    return true;
}

void Drive::release_all()
{
    for (int i = 0; i < 2; ++i)
    {
        close_fd(channels_[i].pwm_fd);
        close_fd(channels_[i].low_fd);
        close_fd(channels_[i].encoder_fd);
        channels_[i] = Channel{};
        counts_[i].store(0);
        pwm_out_[i].store(0);
    }
    close_fd(key_fd_);
    close_fd(lock_fd_);
    moving_.store(false);
}

/*
 * ========== worker_loop ==========
 * 旧车同款：固定 10ms 节拍。
 */
void Drive::worker_loop()
{
    auto next_tick = std::chrono::steady_clock::now();
    bool enabled = false;  // 仅 K2 切换许可，等人时按停会取消自动恢复。

    while (running_.load() && !(stop_requested_ && stop_requested_->load()))
    {
        // ----- KEY2 -----
        std::uint8_t level = 255;
        if (read(key_fd_, &level, sizeof(level)) < 0 || level > 1)
        {
            std::fputs("KEY2 读取失败，停车。\n", stderr);
            set_drive_open(false);
            moving_.store(false);
            break;
        }
        const bool pressed = (level == 0);

        if (pressed != key_prev_sample_)
        {
            key_prev_sample_ = pressed;
            key_samples_ = 0;
        }
        if (key_samples_ < debounce_samples)
        {
            ++key_samples_;
        }
        const bool toggle =
            (key_samples_ == debounce_samples) && pressed && !key_stable_pressed_;
        if (key_samples_ == debounce_samples)
        {
            key_stable_pressed_ = pressed;
        }

        // ----- 编码器（约 10ms 一次，PI 才对得上增益）-----
        if (!sample_encoders())
        {
            std::fputs("编码器读失败，停车。\n", stderr);
            set_drive_open(false);
            moving_.store(false);
            break;
        }

        const bool was_moving = moving_.load();
        if (toggle) enabled = !enabled;
        const bool next = enabled && !(pedestrian_ && pedestrian_->waiting());

        if (next != was_moving)
        {
            reset_pids();
            if (!next)
            {
                set_drive_open(false);
            }
            moving_.store(next);
            std::printf("电机 %s\n", next ? "启动" : "停止");
            std::fflush(stdout);
        }

        if (next)
        {
            if (speed_target_ > 0)
            {
                if (!apply_closed_loop(turn_ratio_.load()))
                {
                    std::fputs("闭环输出失败，停车。\n", stderr);
                    set_drive_open(false);
                    moving_.store(false);
                    break;
                }
            }
            else if (!set_drive_open(true))
            {
                moving_.store(false);
                break;
            }
        }

        // ----- 对齐 10ms 节拍；落后就从现在重新排 -----
        next_tick += poll_interval;
        const auto now = std::chrono::steady_clock::now();
        if (next_tick <= now)
        {
            next_tick = now + poll_interval;
        }
        std::this_thread::sleep_until(next_tick);
    }

    set_drive_open(false);
    moving_.store(false);
    running_.store(false);
}

bool Drive::start(int speed_target, int reverse_inner, const Pedestrian* pedestrian,
                  const std::atomic<bool>* stop_requested)
{
    if (running_.load())
    {
        return true;
    }

    if (worker_.joinable()) stop();  // 上次因设备错误提前退出，先回收线程和句柄
    stop_requested_ = stop_requested;
    pedestrian_ = pedestrian;
    speed_target_ = speed_target;
    reverse_inner_ = reverse_inner;

    if (!lock_motors())
    {
        std::fputs("电机锁占用：是否已有电机程序在跑？\n", stderr);
        return false;
    }

    key_fd_ = open_chr(CAR_KEY2_PATH, O_RDONLY);
    if (key_fd_ < 0)
    {
        std::fputs("打开 KEY2 失败。\n", stderr);
        release_all();
        return false;
    }

    if (!open_encoders() || !open_outputs())
    {
        release_all();
        return false;
    }

    key_stable_pressed_ = true;
    key_prev_sample_ = true;
    key_samples_ = 0;
    moving_.store(false);
    zebra_visible_.store(false);
    turn_ratio_.store(0.0f);

    running_.store(true);
    worker_ = std::thread(&Drive::worker_loop, this);

    std::printf("电机就绪，10ms 速度环，目标 %d，KEY2 启停，差速%s。\n",
                speed_target_, CAR_DIFF_ENABLE ? "开启" : "关闭");
    return true;
}

void Drive::stop()
{
    running_.store(false);
    // 按键或编码器故障也可能让线程先退出，此时仍需 join。
    if (worker_.joinable()) worker_.join();
    // worker 退出时已停车；这里再清一次 fd
    if (lock_fd_ >= 0 || key_fd_ >= 0)
    {
        set_drive_open(false);
        reset_pids();
        release_all();
    }
}

void Drive::update(float turn_ratio, bool zebra_visible)
{
    // 主循环投递限速状态和差速比，PI 在 10ms 线程里执行。
    if (!running_.load())
    {
        return;
    }
    zebra_visible_.store(zebra_visible);
    turn_ratio_.store(std::clamp(turn_ratio, -1.0f, 1.0f));
}
