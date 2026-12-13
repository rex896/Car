#include "steer.hpp"

#include <algorithm>  // std::clamp
#include <cmath>      // std::lround
#include <cstdio>     // std::snprintf、fputs、printf
#include <fcntl.h>    // open 的 O_WRONLY
#include <fstream>    // 读 sysfs 文本
#include <string>     // std::string
#include <unistd.h>   // write、lseek、close、access

/*
 * steer.cpp —— 舵机跟线（单线程版）
 * 对照旧工程 servo_follow.cpp，但去掉后台线程：
 *   start 打开 PWM → 每帧 update 算角并写 duty → stop 回中关闭
 */

namespace
{
// 龙芯 SoC 上舵机占用的 PWM 通道（与 servo_test.sh 一致）
constexpr char pwm_path[] =
    "/sys/devices/platform/soc/1611b020.pwm/pwm/pwmchip2/pwm0";
// 测试脚本创建的锁；没有锁说明没按正确方式接管 PWM
constexpr char lock_path[] = "/tmp/rex-servo-test.lock";
// 丢线超过这么久（毫秒）就强制回中
constexpr auto lost_timeout =
    std::chrono::milliseconds(CAR_FRAME_TIMEOUT_MS);

/*
 * 读 pwm 目录下某个文件的内容（去掉空白后返回）。
 * 例如 pwm_setting("period") → "20000000"
 */
std::string pwm_setting(const char* name)
{
    // 拼出完整路径：.../pwm0/period
    std::ifstream input(std::string(pwm_path) + '/' + name);
    std::string value;   // 存放读到的字符串
    input >> value;      // 按空白分隔读一个词
    return value;        // 读失败则是空串
}
}  // namespace

/*
 * ========== 析构 ==========
 * 对象销毁时一定回中并关文件，避免舵机停在打死角度。
 */
Steer::~Steer()
{
    stop();  // 里面会判断 fd 是否有效
}

/*
 * ========== pwm_ok ==========
 * 确认测试脚本已经把通道配成：50Hz、使能、反向极性。
 */
bool Steer::pwm_ok()
{
    // 锁目录必须存在（mkdir 出来的），证明脚本还在托管这条 PWM
    if (access(lock_path, F_OK) != 0)
    {
        return false;
    }
    // period=20ms → 50Hz；enable=1；polarity=inversed（逐飞驱动极性）
    return pwm_setting("period") == "20000000" &&
           pwm_setting("enable") == "1" &&
           pwm_setting("polarity") == "inversed";
}

/*
 * ========== write_angle ==========
 * 舵机角度 → 脉宽纳秒 → 写入 duty_cycle。
 * 公式与旧车一致：0°≈0.5ms，90°≈1.5ms，180°≈2.5ms。
 * 中位 88 → 约 1.478ms。
 */
bool Steer::write_angle(int angle)
{
    if (duty_fd_ < 0)  // 还没 start，不能写
    {
        return false;
    }
    // (angle*1000000+45)/90 是带四舍五入的整数除法
    const int pulse_ns = 500000 + (angle * 1000000 + 45) / 90;
    char value[16];  // 写给 sysfs 的文本，如 "1477778\n"
    const int size = std::snprintf(value, sizeof(value), "%d\n", pulse_ns);
    if (size <= 0)   // 格式化失败（几乎不会）
    {
        return false;
    }
    // sysfs 每次写前要把文件偏移拨回开头
    if (lseek(duty_fd_, 0, SEEK_SET) < 0)
    {
        return false;
    }
    // 必须一次写完 size 字节才算成功
    return write(duty_fd_, value, static_cast<size_t>(size)) == size;
}

/*
 * ========== start ==========
 * 打开 duty_cycle，先打到中位。失败时打印原因，预览仍可继续只看图。
 */
bool Steer::start()
{
    if (duty_fd_ >= 0)  // 已经打开过，别重复开
    {
        return true;
    }
    if (!pwm_ok())  // 没跑脚本 / 参数不对
    {
        std::fputs(
            "舵机未就绪：请先在板子上运行  sh servo_test.sh --follow\n",
            stderr);
        return false;
    }

    // 只写占空比；period/enable 由脚本负责
    const std::string duty_path = std::string(pwm_path) + "/duty_cycle";
    duty_fd_ = open(duty_path.c_str(), O_WRONLY | O_CLOEXEC);
    if (duty_fd_ < 0)
    {
        std::perror("打开舵机 duty_cycle 失败");
        return false;
    }

    angle_ = CAR_SERVO_CENTER;           // 软件状态也先置中
    have_previous_error_ = false;        // 清 D 项历史
    last_valid_ = {};                    // 还没有“有效线”时刻
    if (!write_angle(angle_))            // 硬件先回到中位
    {
        std::fputs("写舵机中位失败。\n", stderr);
        close(duty_fd_);
        duty_fd_ = -1;
        return false;
    }

    std::printf("舵机已启动：中位 %d，限幅 ±%.0f。\n",
                CAR_SERVO_CENTER, CAR_SERVO_MAX_ANGLE);
    return true;
}

/*
 * ========== stop ==========
 * 回中并关闭文件；不卸载 PWM（那是脚本 EXIT 时的事）。
 */
void Steer::stop()
{
    if (duty_fd_ < 0)  // 本来就没开
    {
        return;
    }
    write_angle(CAR_SERVO_CENTER);  // 尽量回中；失败也继续关
    close(duty_fd_);
    duty_fd_ = -1;
    angle_ = CAR_SERVO_CENTER;
    have_previous_error_ = false;
}

/*
 * ========== update ==========
 * 每帧调用一次：
 *   有线 → P(+D) 算角并限幅，写 PWM
 *   丢线 → 保持上次角；超过 CAR_FRAME_TIMEOUT_MS 回中
 * 返回当前 angle_。
 */
int Steer::update(const TrackResult& track)
{
    if (duty_fd_ < 0)  // 未 start：只返回软件角，不碰硬件
    {
        return angle_;
    }

    const auto now = std::chrono::steady_clock::now();  // 本帧时间戳

    if (track.valid)  // 本帧双边可信，可以跟线
    {
        float error_rate = 0.0f;  // 误差变化率（像素/秒），给 D 项

        // 只有连续有效帧才算 D，避免刚找回线时猛打一把
        if (have_previous_error_ && last_valid_.time_since_epoch().count() != 0)
        {
            const auto dt = now - last_valid_;  // 距上一有效帧多久
            // 时间要落在 (0, 超时) 内，太大说明中间断过，不算
            if (dt > std::chrono::steady_clock::duration::zero() &&
                dt < lost_timeout)
            {
                const float dt_s =
                    std::chrono::duration<float>(dt).count();  // 换成秒
                // (本帧误差 - 上帧误差) / 时间 = 变化有多快
                error_rate =
                    (track.error_px - previous_error_px_) / dt_s;
            }
        }

        previous_error_px_ = track.error_px;  // 留给下一帧做 D
        have_previous_error_ = true;
        last_valid_ = now;                    // 刷新“还有线”的时间

        // P：error 偏右为正 → 要右转 → 角度减小（小于中位）
        // D：误差变大得快就多打一点舵，抑制摆振
        // clamp：相对中位最多 ±CAR_SERVO_MAX_ANGLE
        const float correction = std::clamp(
            CAR_ANGLE_PER_PIXEL * track.error_px + CAR_SERVO_KD * error_rate,
            -CAR_SERVO_MAX_ANGLE,
            CAR_SERVO_MAX_ANGLE);

        // 中位减去修正量；lround 四舍五入成整数角度
        const int next =
            CAR_SERVO_CENTER - static_cast<int>(std::lround(correction));

        if (next != angle_)  // 角变了才写 sysfs，少做无用 I/O
        {
            if (write_angle(next))
            {
                angle_ = next;
            }
        }
    }
    else  // 本帧没找到可靠边线
    {
        have_previous_error_ = false;  // 下次找回线时 D 项从零开始

        // 从来没找到过线，或丢线已经超过超时 → 回中
        const bool never_seen =
            last_valid_.time_since_epoch().count() == 0;
        const bool timed_out =
            !never_seen && (now - last_valid_ >= lost_timeout);

        if (never_seen || timed_out)
        {
            if (angle_ != CAR_SERVO_CENTER && write_angle(CAR_SERVO_CENTER))
            {
                angle_ = CAR_SERVO_CENTER;
            }
        }
        // 否则：保持 angle_ 不动（短暂丢线不乱拧）
    }

    return angle_;
}

/*
 * ========== turn_ratio ==========
 * 把舵角映射到 [-1,1]，给以后差速用：
 *   >0 左转（角大于中位），<0 右转。
 */
float Steer::turn_ratio() const
{
    const float ratio =
        static_cast<float>(angle_ - CAR_SERVO_CENTER) / CAR_SERVO_MAX_ANGLE;
    return std::clamp(ratio, -1.0f, 1.0f);
}

void Steer::hold_angle(int angle)
{
    have_previous_error_ = false;
    if (duty_fd_ >= 0 && angle != angle_ && write_angle(angle))
        angle_ = angle;
}
