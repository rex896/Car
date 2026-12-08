#include "app_preview.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>

#include "car_config.h"
#include "drive.hpp"
#include "steer.hpp"
#include "track.hpp"
#include "vision.hpp"
#include "zf_common_font.hpp"

namespace
{
/*
 * ========== draw_status ==========
 * 在 canvas 指定位置画一行白字（先画到 mask，再按 mask 填白色）。
 */
void draw_status(cv::Mat& canvas, cv::Mat& mask, int y, int x, const char* text)
{
    mask.setTo(0);
    cv::putText(mask, text, cv::Point(x, 17), cv::FONT_HERSHEY_SIMPLEX,
                0.55, cv::Scalar(255), 1, cv::LINE_8);
    canvas.rowRange(y, y + mask.rows).setTo(RGB565_WHITE, mask);
}

/*
 * ========== show_to_ips ==========
 * 按 CAR_DISPLAY_ROTATION 旋转后再刷屏。旋转只改显示，不改 track 的坐标。
 */
void show_to_ips(zf_device_ips200& display, const cv::Mat& canvas, cv::Mat& rotated, int rotation)
{
    const cv::Mat* output = &canvas;
    if (rotation != 0)
    {
        // OpenCV：1→顺时针90，2→180，3→逆时针90
        const int rotate_codes[] = {
            cv::ROTATE_90_CLOCKWISE,
            cv::ROTATE_180,
            cv::ROTATE_90_COUNTERCLOCKWISE
        };
        cv::rotate(canvas, rotated, rotate_codes[rotation / 90 - 1]);
        output = &rotated;
    }
    display.show_rgb565_image(0, 0, output->ptr<std::uint16_t>(),
                              output->cols, output->rows,
                              output->cols, output->rows, 0);
}
}

/*
 * ========== app_run_track_preview ==========
 * 阶段2：搜边仍用 160x120；显示时放大铺到 IPS，并按安装方向旋转。
 * 无实车也可先把显示逻辑写好，上板再看旋转角度是否要改 CAR_DISPLAY_ROTATION。
 */
int app_run_track_preview(zf_device_uvc& camera, zf_device_ips200& display)
{
    const int rotation = CAR_DISPLAY_ROTATION;
    const int status_height = CAR_STATUS_HEIGHT;

    // 90/270 时宽高对调，先按“逻辑画布”算，最后再旋转到物理屏
    const bool quarter_turn = (rotation == 90 || rotation == 270);
    const int canvas_width = quarter_turn ? display.get_height() : display.get_width();
    const int canvas_height = quarter_turn ? display.get_width() : display.get_height();

    // 等比放大：尽量铺满，底部留 status_height 给文字
    const double scale = std::min(
        static_cast<double>(canvas_width) / CAR_IMG_W,
        static_cast<double>(canvas_height - status_height) / CAR_IMG_H);
    const cv::Size draw_size(static_cast<int>(CAR_IMG_W * scale),
                             static_cast<int>(CAR_IMG_H * scale));
    // 图像居中；状态栏画在图像下沿
    const cv::Rect image_area((canvas_width - draw_size.width) / 2,
                              (canvas_height - status_height - draw_size.height) / 2,
                              draw_size.width, draw_size.height);

    cv::Mat canvas(canvas_height, canvas_width, CV_16UC1);       // 全屏画布
    cv::Mat preview(CAR_IMG_H, CAR_IMG_W, CV_16UC1);            // 160x120 带边线图
    cv::Mat status_mask(status_height, canvas_width, CV_8UC1);  // 画字用的掩码
    cv::Mat rotated;                                           // 旋转缓冲
    cv::Mat gray;
    cv::Mat binary;
    TrackRow rows[CAR_IMG_H];
    TrackWidth widths[CAR_IMG_H] = {};

    // KEY1：按住学宽；按下沿清空 widths 以便重学
    const int key1_fd = open(CAR_KEY1_PATH, O_RDONLY | O_CLOEXEC);
    bool key1_prev_pressed = true;   // 上电当按下，先松手再认
    bool key1_stable_pressed = true;
    int key1_samples = 0;
    if (key1_fd < 0)
    {
        std::fputs("打开 KEY1 失败：将无法按键学宽。\n", stderr);
    }

    // 阶段3/4：舵机 + 电机（失败则只预览；电机需 KEY2 才会跑）
    Steer steer;
    Drive drive;
    const bool steer_on = steer.start();
    const bool drive_on = drive.start(CAR_SPEED_TARGET_DEFAULT, 0);

    std::printf("循迹：旋转 %d 放大 %.1fx；舵机 %s；电机 %s；KEY1 按住学宽，KEY2 启停。\n",
                rotation, scale,
                steer_on ? "开" : "关",
                drive_on ? "开" : "关");

    canvas.setTo(RGB565_BLACK);  // 开环清一次黑底；循环里只改图像区和状态栏

    while (camera.wait_image_refresh() == 0)
    {
        // ----- KEY1：松开=1 按下=0；消抖后按住=学宽 -----
        bool allow_learn = false;
        if (key1_fd >= 0)
        {
            std::uint8_t level = 255;
            if (read(key1_fd, &level, sizeof(level)) >= 0 && level <= 1)
            {
                const bool pressed = (level == 0);
                if (pressed != key1_prev_pressed)
                {
                    key1_prev_pressed = pressed;
                    key1_samples = 0;
                }
                if (key1_samples < 3)
                {
                    ++key1_samples;
                }
                if (key1_samples == 3)
                {
                    // 刚按下：清空旧学宽，重新标定
                    if (pressed && !key1_stable_pressed)
                    {
                        std::fill_n(widths, CAR_IMG_H, TrackWidth{});
                        std::puts("KEY1：清空赛宽，开始学习…");
                        std::fflush(stdout);
                    }
                    key1_stable_pressed = pressed;
                }
                allow_learn = key1_stable_pressed && pressed;
            }
        }

        const cv::Mat frame = camera.get_frame_mjpg();

        vision_make_binary(frame, gray, binary, CAR_IMG_W, CAR_IMG_H);

        const TrackResult track = find_track(
            gray.ptr<std::uint8_t>(),
            binary.ptr<std::uint8_t>(),
            CAR_IMG_W, CAR_IMG_H,
            rows, widths,
            nullptr,
            allow_learn);

        // 先舵后电机：差速要用 turn_ratio
        steer.update(track);
        drive.update(steer.turn_ratio());  // 启停只靠 KEY2，丢线不停电机

        // 小图上画边线（坐标系仍是 160x120）
        vision_fill_gray_preview(gray.ptr<std::uint8_t>(),
                                 preview.ptr<std::uint16_t>(),
                                 CAR_IMG_W, CAR_IMG_H);
        vision_draw_track(preview.ptr<std::uint16_t>(),
                          CAR_IMG_W, CAR_IMG_H, rows);

        // 只重画图像区（四周黑边开环时清一次即可）
        cv::resize(preview, canvas(image_area), draw_size, 0, 0, cv::INTER_NEAREST);

        char status[64];
        // R=有效行 C=已学宽 Si=半宽补；LRN=按住 KEY1 学宽中
        std::snprintf(status, sizeof(status), "R:%d C:%d Si:%d %s %s",
                      track.valid_rows, track.learned_rows, track.single_rows,
                      allow_learn ? "LRN" : (track.valid ? "OK" : "NO"),
                      drive.moving() ? "RUN" : "STP");

        // 状态字隔 N 帧才 putText；中间帧保留上次字（canvas 状态栏没被清掉）
        static int status_div = 0;
        if (status_div == 0)
        {
            const int status_y = image_area.br().y;
            canvas.rowRange(status_y, status_y + status_height).setTo(RGB565_BLACK);
            draw_status(canvas, status_mask, status_y, image_area.x + 4, status);
        }
        if (++status_div >= CAR_STATUS_EVERY_N)
        {
            status_div = 0;
        }

        show_to_ips(display, canvas, rotated, rotation);

        static int log_div = 0;
        if (++log_div >= 20)
        {
            log_div = 0;
            std::puts(status);
            std::fflush(stdout);
        }
    }

    drive.stop();  // 先停车
    steer.stop();  // 再回中舵机
    if (key1_fd >= 0)
    {
        close(key1_fd);
    }
    canvas.setTo(RGB565_BLACK);
    draw_status(canvas, status_mask, image_area.br().y, image_area.x + 4, "CAMERA LOST");
    show_to_ips(display, canvas, rotated, rotation);
    std::fputs("摄像头断了。\n", stderr);
    return 1;
}
