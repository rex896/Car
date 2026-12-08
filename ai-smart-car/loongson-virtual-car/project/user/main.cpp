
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

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <getopt.h>

#include "motor_run.hpp"
#include "servo_follow.hpp"
#include "track_preview.hpp"
#include "zf_common_font.hpp"
#include "zf_device_ips200_fb.hpp"
#include "zf_device_uvc.hpp"

namespace
{
// 屏幕与曝光参数。旋转只作用于车载屏上的显示。
constexpr int status_height = 24;      // 状态栏高度，单位为屏幕像素。
constexpr int default_rotation = 180; // 按当前屏幕安装方向默认转 180 度，可用 --rotate 覆盖。
constexpr int min_exposure = 1;       // --exposure 的允许下限，使用摄像头曝光控制值。
constexpr int max_exposure = 2500;    // 摄像头报告的曝光控制上限，可用值还受当前帧率影响。

constexpr bool stop_motor_on_line_loss = false; // 调试时允许无边线试车，摄像头断流仍停机。

void print_usage(const char* program)
{
    std::printf("架空反转试验：%s --bench-reverse\n", program);
    std::printf("用法：%s [--exposure 1..2500] [--rotate 0|90|180|270] [--speed COUNT] [--reverse-inner COUNT] [/dev/videoN]\n", program);
}

bool parse_int(const char* text, int minimum, int maximum, int& value)
{
    char* end = nullptr;
    errno = 0;
    const long parsed = std::strtol(text, &end, 10);
    if (errno != 0 || end == text || *end != '\0' || parsed < minimum || parsed > maximum)
    {
        return false;
    }
    value = static_cast<int>(parsed);
    return true;
}

std::uint16_t gray_to_rgb565(std::uint8_t gray)
{
    return static_cast<std::uint16_t>(((gray & 0xf8) << 8) | ((gray & 0xfc) << 3) | (gray >> 3));
}

void fill_yellow_row(std::uint8_t* gray, std::uint8_t* roadside, const std::uint8_t* yellow,
                     const std::uint8_t* blue_samples, int width, int fallback)
{
    constexpr int sample_radius = 8; // 在同一行黄带两侧找蓝色背景，单位为像素。
    for (int x = 0; x < width;)
    {
        if (yellow[x] == 0)
        {
            ++x;
            continue;
        }

        const int first = x;
        while (x < width && yellow[x] != 0)
        {
            ++x;
        }
        const int last = x - 1;

        int left = first - 1;
        const int left_limit = std::max(0, first - sample_radius);
        while (left >= left_limit && blue_samples[left] == 0)
        {
            --left;
        }
        int right = last + 1;
        const int right_limit = std::min(width - 1, last + sample_radius);
        while (right <= right_limit && blue_samples[right] == 0)
        {
            ++right;
        }

        const bool have_left = left >= left_limit;
        const bool have_right = right <= right_limit;
        // 只有临近像素后面紧接蓝色时，才顺带覆盖一列被屏摄混色的边缘。
        const int begin = have_left && first - left > 1 && first - left <= 3 ? first - 1 : first;
        const int end = have_right && right - last > 1 && right - last <= 3 ? last + 1 : last;
        const int left_gray = have_left ? gray[left] : have_right ? gray[right] : fallback;
        const int right_gray = have_right ? gray[right] : left_gray;

        for (int col = begin; col <= end; ++col)
        {
            int value = left_gray;
            if (have_left && have_right)
            {
                const int span = right - left;
                value = (left_gray * (right - col) + right_gray * (col - left) + span / 2) / span;
            }
            gray[col] = static_cast<std::uint8_t>(value);
            roadside[col] = 255;
        }
    }
}

void draw_status(cv::Mat& canvas, cv::Mat& mask, int y, int x, const char* text)
{
    mask.setTo(0);
    cv::putText(mask, text, cv::Point(x, 17), cv::FONT_HERSHEY_SIMPLEX,
                0.55, cv::Scalar(255), 1, cv::LINE_8);
    canvas.rowRange(y, y + mask.rows).setTo(RGB565_WHITE, mask);
}

void show_preview(zf_device_ips200& display, const cv::Mat& canvas, cv::Mat& rotated, int rotation)
{
    const cv::Mat* output = &canvas;
    if (rotation != 0)
    {
        const int rotate_codes[] = {cv::ROTATE_90_CLOCKWISE, cv::ROTATE_180, cv::ROTATE_90_COUNTERCLOCKWISE};
        cv::rotate(canvas, rotated, rotate_codes[rotation / 90 - 1]);
        output = &rotated;
    }
    display.show_rgb565_image(0, 0, output->ptr<std::uint16_t>(),
                             output->cols, output->rows, output->cols, output->rows, 0);
}
}

int main(int argc, char** argv)
{
    if (argc == 2 && std::strcmp(argv[1], "--bench-reverse") == 0)
    {
        MotorRun motors;
        return motors.bench_reverse();
    }

    int exposure = 0;
    int rotation = default_rotation;
    bool steer = false;
    bool drive = false;
    int speed_target = 0;
    int reverse_target = 0;
    const option options[] = {
        {"exposure", required_argument, nullptr, 'e'},
        {"rotate", required_argument, nullptr, 'r'},
        {"steer", no_argument, nullptr, 's'},
        {"drive", no_argument, nullptr, 'd'},
        {"speed", required_argument, nullptr, 'v'},
        {"reverse-inner", required_argument, nullptr, 'b'},
        {"help", no_argument, nullptr, 'h'},
        {nullptr, 0, nullptr, 0}
    };
    opterr = 0;
    for (int opt; (opt = getopt_long(argc, argv, "e:r:sdv:b:h", options, nullptr)) != -1;)
    {
        switch (opt)
        {
        case 'e':
            if (parse_int(optarg, min_exposure, max_exposure, exposure)) continue;
            break;
        case 'r':
            if (parse_int(optarg, 0, 270, rotation) && rotation % 90 == 0) continue;
            break;
        case 's':
            steer = true;
            continue;
        case 'd':
            drive = true;
            steer = true;
            continue;
        case 'v':
            // --speed 是每约 10 ms 的目标编码器计数，根据本车开环实测选择。
            if (!parse_int(optarg, 1, 32767, speed_target)) break;
            drive = true;
            steer = true;
            continue;
        case 'b':
            if (parse_int(optarg, 0, 100, reverse_target)) continue;
            break;
        case 'h':
            print_usage(argv[0]);
            return 0;
        }
        print_usage(argv[0]);
        return 2;
    }
    if (argc - optind > 1)
    {
        print_usage(argv[0]);
        return 2;
    }

    if (reverse_target > 0 && speed_target == 0)
    {
        std::fputs("--reverse-inner 需要和闭环 --speed 一起使用。\n", stderr);
        return 2;
    }

    const char* camera_path = optind < argc ? argv[optind] : UVC_PATH;
    zf_device_uvc camera;
    if (camera.init(camera_path) < 0)
    {
        std::fprintf(stderr, "无法打开摄像头 %s。\n", camera_path);
        return 1;
    }
    if (camera.get_auto_exposure_mode() != UVC_AUTO_EXPOSURE_DISABLE &&
        camera.set_auto_exposure(UVC_AUTO_EXPOSURE_DISABLE) < 0)
    {
        std::fputs("无法切换到手动曝光。\n", stderr);
        return 1;
    }
    if (exposure != 0 && camera.set_exposure_value(exposure) < 0)
    {
        std::fprintf(stderr, "摄像头拒绝了曝光值 %d。\n", exposure);
        return 1;
    }
    const double current_exposure = camera.get_current_exposure();
    if (exposure != 0)
    {
        std::printf("请求曝光值：%d，", exposure);
    }
    std::printf("摄像头回读曝光值：%.0f。\n", current_exposure);

    zf_device_ips200 display;
    display.init(FB_PATH);
    const cv::Size preview_size(UVC_WIDTH, UVC_HEIGHT);
    const bool quarter_turn = rotation == 90 || rotation == 270;
    const int canvas_width = quarter_turn ? display.get_height() : display.get_width();
    const int canvas_height = quarter_turn ? display.get_width() : display.get_height();

    // 根据屏幕方向等比例放大，状态文字放在图像下方。
    const double scale = std::min(static_cast<double>(canvas_width) / UVC_WIDTH,
                                  static_cast<double>(canvas_height - status_height) / UVC_HEIGHT);
    const cv::Size draw_size(static_cast<int>(UVC_WIDTH * scale), static_cast<int>(UVC_HEIGHT * scale));
    const cv::Rect image_area((canvas_width - draw_size.width) / 2,
                              (canvas_height - status_height - draw_size.height) / 2,
                              draw_size.width, draw_size.height);
    cv::Mat canvas(canvas_height, canvas_width, CV_16UC1);
    cv::Mat preview(preview_size, CV_16UC1);
    cv::Mat status_mask(status_height, canvas_width, CV_8UC1);
    cv::Mat rotated;
    cv::Mat gray;
    cv::Mat binary;
    cv::Mat hsv;
    cv::Mat roadside;
    cv::Mat yellow_mask;
    cv::Mat blue_samples;
    cv::Mat track_gray_buffer;
    std::array<TrackRow, UVC_HEIGHT> rows{};
    std::array<TrackWidth, UVC_HEIGHT> track_widths{};
    ServoFollow steering;
    if (steer && !steering.start())
    {
        std::fputs("舵机通道未就绪，请用舵机测试脚本的 --follow 模式。\n", stderr);
        return 1;
    }
    MotorRun motors;
    if (drive && !motors.start(steering, speed_target, reverse_target))
    {
        std::fputs("电机或 KEY_2 无法初始化，试车未启动。\n", stderr);
        return 1;
    }
    if (speed_target > 0)
    {
        std::printf("闭环目标 %d 计数/10 ms，按 KEY_2 启停。\n", speed_target);
        if (reverse_target > 0)
        {
            std::printf("满舵时内轮目标 -%d 计数/10 ms。\n", reverse_target);
        }
    }
    else if (drive)
    {
        std::printf("开环 %u%%，按 KEY_2 启停电机。\n", MotorRun::configured_duty_percent());
    }
    using Clock = std::chrono::steady_clock;
    auto last_draw = Clock::time_point{};
    auto last_log = Clock::time_point{};
    std::puts("循迹预览：红色左边线，青色右边线，绿色中线。");

    while (camera.wait_image_refresh() == 0)
    {
        const auto now = Clock::now();
        if (now - last_draw < std::chrono::milliseconds(50))
        {
            continue;
        }
        last_draw = now;

        const cv::Mat frame = camera.get_frame_mjpg();
        if (frame.channels() == 1)
        {
            gray = frame;
        }
        else
        {
            cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
        }
        if (gray.size() != preview_size)
        {
            cv::resize(gray, gray, preview_size, 0, 0, cv::INTER_AREA);
        }

        const auto* pixels = gray.ptr<std::uint8_t>();
        cv::Mat track_gray = gray;
        const std::uint8_t* ground = nullptr;
        if (frame.channels() == 3)
        {
            cv::cvtColor(frame, hsv, cv::COLOR_BGR2HSV);
            cv::inRange(hsv, cv::Scalar(82, 35, 25), cv::Scalar(135, 255, 255), roadside);
            if (roadside.size() != preview_size)
            {
                cv::resize(roadside, roadside, preview_size, 0, 0, cv::INTER_NEAREST);
            }
            const cv::Mat near_ground = roadside.rowRange(UVC_HEIGHT / 2, UVC_HEIGHT);
            // 低半幅有足够蓝色时，才拿它作为背景亮度参考。
            if (cv::countNonZero(near_ground) >= UVC_WIDTH * UVC_HEIGHT / 100)
            {
                cv::inRange(hsv, cv::Scalar(16, 100, 70), cv::Scalar(40, 255, 255), yellow_mask);
                if (yellow_mask.size() != preview_size)
                {
                    cv::resize(yellow_mask, yellow_mask, preview_size, 0, 0, cv::INTER_NEAREST);
                }
                if (cv::countNonZero(yellow_mask) > 0)
                {
                    // 白道可能偏蓝，取背景亮度时只采饱和度较高的蓝色。
                    cv::inRange(hsv, cv::Scalar(82, 90, 25), cv::Scalar(135, 255, 255), blue_samples);
                    if (blue_samples.size() != preview_size)
                    {
                        cv::resize(blue_samples, blue_samples, preview_size, 0, 0, cv::INTER_NEAREST);
                    }
                    const double blue_gray = cv::mean(gray, blue_samples)[0];
                    if (blue_gray > 0.0)
                    {
                        gray.copyTo(track_gray_buffer);
                        const int fallback = cvRound(blue_gray);
                        for (int y = 0; y < track_gray_buffer.rows; ++y)
                        {
                            fill_yellow_row(track_gray_buffer.ptr<std::uint8_t>(y),
                                            roadside.ptr<std::uint8_t>(y),
                                            yellow_mask.ptr<std::uint8_t>(y),
                                            blue_samples.ptr<std::uint8_t>(y),
                                            track_gray_buffer.cols, fallback);
                        }
                        track_gray = track_gray_buffer;
                    }
                }
                ground = roadside.ptr<std::uint8_t>();
            }
        }

        // 二值化和灰度差校验用同一张处理后的灰度图。
        cv::adaptiveThreshold(track_gray, binary, 1, cv::ADAPTIVE_THRESH_MEAN_C, cv::THRESH_BINARY, 21, 0);
        const auto track = find_track(track_gray.ptr<std::uint8_t>(), binary.ptr<std::uint8_t>(),
                                      UVC_WIDTH, UVC_HEIGHT, rows.data(), track_widths.data(), ground);
        if (steer && !steering.healthy())
        {
            std::fputs("舵机输出失败，退出原地联动。\n", stderr);
            return 1;
        }
        const int angle = steer ? steering.update(track) : 0;
        if (drive)
        {
            if (!motors.healthy())
            {
                std::fputs("电机或按键读写失败，退出试车。\n", stderr);
                return 1;
            }
            motors.update(!stop_motor_on_line_loss || track.valid);
        }
        auto* preview_pixels = preview.ptr<std::uint16_t>();
        for (std::size_t i = 0; i < preview.total(); ++i)
        {
            preview_pixels[i] = gray_to_rgb565(pixels[i]);
        }
        for (int y = 0; y < UVC_HEIGHT; ++y)
        {
            const auto& row = rows[y];
            auto* line = preview.ptr<std::uint16_t>(y);
            if (row.left >= 0)
            {
                line[row.left] = RGB565_RED;
            }
            if (row.right >= 0)
            {
                line[row.right] = RGB565_CYAN;
            }
            if (row.center >= 0)
            {
                line[row.center] = RGB565_GREEN;
            }
        }

        char status[32];
        if (track.valid)
        {
            std::snprintf(status, sizeof(status), "Rows:%d Err:%+.1f", track.valid_rows, track.error_px);
        }
        else
        {
            std::snprintf(status, sizeof(status), "Rows:%d NO LINE", track.valid_rows);
        }

        if (drive)
        {
            const auto length = std::strlen(status);
            if (motors.moving() && speed_target > 0)
            {
                std::snprintf(status + length, sizeof(status) - length, " M:CL");
            }
            else if (motors.moving())
            {
                std::snprintf(status + length, sizeof(status) - length, " M:%u%%",
                              MotorRun::configured_duty_percent());
            }
            else
            {
                std::snprintf(status + length, sizeof(status) - length, " M:OFF");
            }
        }
        canvas.setTo(RGB565_BLACK);
        cv::resize(preview, canvas(image_area), draw_size, 0, 0, cv::INTER_NEAREST);
        draw_status(canvas, status_mask, image_area.br().y, image_area.x + 4, status);
        show_preview(display, canvas, rotated, rotation);
        if (now - last_log >= std::chrono::seconds(1))
        {
            if (steer) std::printf("%s  Servo:%d", status, angle);
            else std::fputs(status, stdout);
            if (drive && motors.has_encoders())
            {
                std::printf("  VL:%d VR:%d", motors.left_count(), motors.right_count());
            }
            if (drive && speed_target > 0)
            {
                std::printf("  PWM:%.1f%%/%.1f%%", motors.left_pwm() / 10.0, motors.right_pwm() / 10.0);
            }
            std::printf("  Cal:%d Single:%d", track.learned_rows, track.single_rows);
            std::putchar('\n');
            std::fflush(stdout);
            last_log = now;
        }
    }

    if (drive) motors.update(false);
    if (steer) steering.camera_lost();
    canvas.setTo(RGB565_BLACK);
    draw_status(canvas, status_mask, image_area.br().y, image_area.x + 4, "CAMERA LOST");
    show_preview(display, canvas, rotated, rotation);
    std::fputs("摄像头采图中断。\n", stderr);
    return 1;
}
