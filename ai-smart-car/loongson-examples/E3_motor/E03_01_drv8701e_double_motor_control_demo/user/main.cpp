
/*********************************************************************************************************************
* LS2K0300 Opensourec Library 即（LS2K0300 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 本文件是LS2K0300 开源库的一部分
*
* LS2K0300 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
*
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
*
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
*
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
*
* 文件名称          main
* 公司名称          成都逐飞科技有限公司
* 适用平台          LS2K0300
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者           备注
* 2025-12-27        大W            first version
********************************************************************************************************************/
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <limits>
#include <sys/file.h>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>

#include "zf_driver_pwm.hpp"

namespace
{
// HIP4082 V2.0：1A 接 P86，1B 接 P73；2A 接 P87，2B 接 P76。
// 沿用双 PWM 的单方向控制方式，A 输出 PWM，B 全程保持低电平。
constexpr unsigned int test_duty_percent = 30;
constexpr auto test_time = std::chrono::seconds(1);
constexpr auto stop_poll_interval = std::chrono::milliseconds(10);

volatile std::sig_atomic_t stop_requested = 0;

void request_stop(int)
{
    stop_requested = 1;
}

struct MotorChannel
{
    const char* pwm_path;
    const char* low_path;
    int pwm_fd = -1;
    int low_fd = -1;
    std::uint16_t test_duty = 0;

    ~MotorChannel()
    {
        if (pwm_fd >= 0)
        {
            close(pwm_fd);
        }
        if (low_fd >= 0)
        {
            close(low_fd);
        }
    }
};

int open_device(const char* path)
{
    // 读写现有设备节点，避免设备缺失时误创建普通文件。
    const int fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0)
    {
        std::perror(path);
        return -1;
    }

    struct stat info = {};
    if (fstat(fd, &info) < 0 || !S_ISCHR(info.st_mode))
    {
        std::fprintf(stderr, "%s 无法作为字符设备使用。\n", path);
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

bool stop_motors(const MotorChannel (&motors)[2])
{
    const char low_level = '0';
    const std::uint16_t zero_duty = 0;
    bool stopped = true;

    // 先拉低两路 B，再清零两路 A。单路失败时继续尝试其余输出。
    for (const auto& motor : motors)
    {
        stopped = write_device(motor.low_fd, &low_level, sizeof(low_level)) && stopped;
    }
    for (const auto& motor : motors)
    {
        stopped = write_device(motor.pwm_fd, &zero_duty, sizeof(zero_duty)) && stopped;
    }
    return stopped;
}

enum class MotorTest
{
    stopped,
    both,
    motor1,
    motor2
};

int run_motor_demo(MotorTest mode)
{
    MotorChannel motors[] = {
        {ZF_PWM_MOTOR_1, ZF_GPIO_MOTOR_1},
        {ZF_PWM_MOTOR_2, ZF_GPIO_MOTOR_2},
    };
    for (auto& motor : motors)
    {
        motor.low_fd = open_device(motor.low_path);
        motor.pwm_fd = open_device(motor.pwm_path);
    }

    if (!stop_motors(motors))
    {
        std::fputs("电机输出初始化清零失败，请检查设备节点和驱动。\n", stderr);
        return 1;
    }

    for (auto& motor : motors)
    {
        pwm_info info = {};
        const ssize_t bytes_read = read(motor.pwm_fd, &info, sizeof(info));
        if (bytes_read != static_cast<ssize_t>(sizeof(info)) ||
            info.freq == 0 || info.duty_max < 100 / test_duty_percent ||
            info.duty_max > std::numeric_limits<std::uint16_t>::max())
        {
            std::fprintf(stderr, "%s 的 PWM 参数无效，电机保持停机。\n", motor.pwm_path);
            return 1;
        }
        motor.test_duty = static_cast<std::uint16_t>(info.duty_max * test_duty_percent / 100);
        std::printf("%s：频率 %u Hz，最大占空比计数 %u。\n",
                    motor.pwm_path, info.freq, info.duty_max);
    }

    if (mode == MotorTest::stopped || stop_requested)
    {
        std::puts("两路输出已清零。--motor1 或 --motor2 分别点动，--test 同时点动。");
        return 0;
    }

    bool started = true;
    const auto deadline = std::chrono::steady_clock::now() + test_time;
    for (std::size_t i = 0; i < sizeof(motors) / sizeof(motors[0]); ++i)
    {
        const auto channel = i == 0 ? MotorTest::motor1 : MotorTest::motor2;
        if (mode != MotorTest::both && mode != channel)
        {
            continue;
        }
        const auto& motor = motors[i];
        if (stop_requested)
        {
            break;
        }
        if (!write_device(motor.pwm_fd, &motor.test_duty, sizeof(motor.test_duty)))
        {
            started = false;
            break;
        }
    }

    while (started && !stop_requested && std::chrono::steady_clock::now() < deadline)
    {
        std::this_thread::sleep_for(stop_poll_interval);
    }

    if (!stop_motors(motors))
    {
        std::fputs("电机输出清零失败，请切断电机供电。\n", stderr);
        return 1;
    }
    if (!started)
    {
        std::fputs("测试占空比写入失败，两路输出已清零。\n", stderr);
        return 1;
    }

    std::puts("测试结束，两路输出已清零。");
    return 0;
}
}

int main(int argc, char** argv)
{
    MotorTest mode = MotorTest::stopped;
    if (argc == 2)
    {
        if (std::strcmp(argv[1], "--test") == 0) mode = MotorTest::both;
        if (std::strcmp(argv[1], "--motor1") == 0) mode = MotorTest::motor1;
        if (std::strcmp(argv[1], "--motor2") == 0) mode = MotorTest::motor2;
    }
    if (argc != 1 && mode == MotorTest::stopped)
    {
        std::fprintf(stderr, "用法：%s [--test|--motor1|--motor2]\n", argv[0]);
        return 2;
    }

    struct sigaction action = {};
    action.sa_handler = request_stop;
    sigemptyset(&action.sa_mask);
    const int stop_signals[] = {SIGINT, SIGTERM, SIGHUP};
    for (const int signal_number : stop_signals)
    {
        if (sigaction(signal_number, &action, nullptr) < 0)
        {
            std::perror("sigaction");
            return 1;
        }
    }

    // 用独立的锁避免重复打开 PWM，驱动关闭任一 PWM 句柄时会停止该路。
    const int lock_fd = open("/tmp/rex-hip4082-motor.lock", O_RDWR | O_CREAT | O_CLOEXEC | O_NOFOLLOW, 0600);
    if (lock_fd < 0)
    {
        std::perror("打开电机例程锁");
        return 1;
    }
    if (flock(lock_fd, LOCK_EX | LOCK_NB) < 0)
    {
        std::perror("获取电机例程锁");
        close(lock_fd);
        return 1;
    }

    const int result = run_motor_demo(mode);
    close(lock_fd);
    return result;
}
