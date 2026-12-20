#include "ring_yaw.hpp"
#include "zf_device_imu.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <unistd.h>

namespace
{
// 与惯导测试工程和当前逐飞内核一致：±2000 °/s、±8 g。
constexpr double gyro_scale = 14.3;
constexpr double accel_scale = 4098.0;
constexpr auto period = std::chrono::milliseconds(10);
constexpr auto max_gap = std::chrono::milliseconds(100);

// IIO 每次从属性起点读。读取失败不能当作车身角速度为零。
bool read_raw(int fd, int& value)
{
    char buf[48]{};
    const auto n = pread(fd, buf, sizeof(buf) - 1, 0);
    if (n <= 0) return false;
    char* end = nullptr;
    const long v = std::strtol(buf, &end, 10);
    if (end == buf || (*end != '\n' && *end != '\0') || v < -32768 || v > 32767)
        return false;
    value = static_cast<int>(v);
    return true;
}

struct Moments
{
    int count = 0;
    double mean = 0, m2 = 0;

    void add(double v)
    {
        ++count;
        const double diff = v - mean;
        mean += diff / count;
        m2 += diff * (v - mean);
    }

    double sigma() const { return std::sqrt(m2 / (count - 1)); }
};
}

RingYaw::~RingYaw()
{
    running_.store(false);
    if (worker_.joinable()) worker_.join();
    if (gyro_fd_ >= 0) close(gyro_fd_);
}

bool RingYaw::start()
{
    if (gyro_fd_ >= 0) return running_.load();
    // 内核启动时已探测型号。只读检查，避免运行中重置 SPI 设备。
    const int type_fd = open(IMU_EVENT_PATH, O_RDONLY | O_CLOEXEC);
    if (type_fd < 0) return false;
    int type = 0;
    const bool found = read_raw(type_fd, type) && type == DEV_IMU963RA;
    close(type_fd);
    if (!found) return false;

    gyro_fd_ = open(IMU_GYRO_Z_PATH, O_RDONLY | O_CLOEXEC);
    if (gyro_fd_ < 0) return false;
    const int acc_fd = open(IMU_ACC_Z_PATH, O_RDONLY | O_CLOEXEC);
    if (acc_fd < 0) return false;

    // 复用旧工程的静止均值和样本标准差判定。校零完成前不开电机线程。
    Moments acc, gyro;
    auto next = Clock::now();
    for (int i = 0; i < 200; ++i)
    {
        int az, gz;
        if (!read_raw(acc_fd, az) || !read_raw(gyro_fd_, gz))
        {
            close(acc_fd);
            return false;
        }
        acc.add(az);
        gyro.add(gz);
        next += period;
        std::this_thread::sleep_until(next);
    }
    close(acc_fd);
    if (std::abs(acc.mean) < 0.85 * accel_scale || std::abs(acc.mean) > 1.2 * accel_scale ||
        acc.sigma() > 0.03 * accel_scale || gyro.sigma() > 3 * gyro_scale ||
        std::abs(gyro.mean) > 3 * gyro_scale)
    {
        std::fputs("IMU 校零失败，请检查安装并静止重试。\n", stderr);
        return false;
    }

    // Z 轴倒装时反号，车身左转统一为正。
    sign_ = acc.mean >= 0 ? 1.0 : -1.0;
    bias_ = gyro.mean;
    std::printf("IMU963RA 校零完成，Z 符号 %+.0f，零偏 %.2f，标准差 %.3f 度/秒。\n",
                sign_, bias_, gyro.sigma() / gyro_scale);
    updated_ = Clock::now();
    running_.store(true);
    worker_ = std::thread(&RingYaw::sample, this);
    return true;
}

void RingYaw::sample()
{
    auto previous = Clock::now();
    auto next = previous;
    double last_rate = 0;
    while (running_.load())
    {
        next += period;
        std::this_thread::sleep_until(next);
        int raw = 0;
        const bool ok = read_raw(gyro_fd_, raw);
        const auto now = Clock::now();
        if (!ok || now - previous > max_gap || raw <= -32767 || raw >= 32767)
        {
            running_.store(false);
            std::fputs("IMU 数据异常，已切回 V6.1 视觉出环。\n", stderr);
            return;
        }
        double rate = sign_ * (raw - bias_) / gyro_scale;
        if (std::abs(rate) < 0.8) rate = 0;  // 抑制停等时的静止噪声，单位为度/秒
        const double dt = std::chrono::duration<double>(now - previous).count();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            // 保留正负号，右转抵消左转。累计值跨过 180° 时也不折返。
            yaw_ += (last_rate + rate) * 0.5 * dt;
            updated_ = now;
        }
        previous = now;
        last_rate = rate;
        if (now - next >= period) next = now;
    }
}

std::optional<double> RingYaw::degrees() const
{
    if (!running_.load()) return std::nullopt;
    std::lock_guard<std::mutex> lock(mutex_);
    if (Clock::now() - updated_ > max_gap) return std::nullopt;
    return yaw_;
}
