#include "app_preview.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <memory>

#include "car_config.h"
#include "drive.hpp"
#include "ground_remap_data.hpp"
#include "roundabout.hpp"
#include "ring_yaw.hpp"
#include "steer.hpp"
#include "track.hpp"
#include "vision.hpp"
#include "yellow_fill.hpp"
#include "zebra.hpp"
#include "pedestrian.hpp"
#include "zf_common_font.hpp"

namespace
{
// 信号处理只置位，电机清零和舵机回中由各自的线程完成。
static_assert(std::atomic<bool>::is_always_lock_free);
std::atomic<bool> drive_exit{false};

void request_drive_exit(int)
{
    drive_exit.store(true);
}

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

// 保持图像比例，避免屏幕缩放改变标定效果。
void draw_ipm_image(const cv::Mat& image, cv::Mat& canvas, const cv::Rect& area,
                    cv::Mat& resized)
{
    cv::resize(image, resized, area.size(), 0, 0, cv::INTER_LINEAR);
    cv::Mat pixels(area.height, area.width, CV_8UC2,
                   canvas.ptr(area.y, area.x), canvas.step);
    cv::cvtColor(resized, pixels, cv::COLOR_BGR2BGR565);
}

// IN 和 R1 的近端前瞻点可能跳到右侧。使用 P 项和分阶段左转下限，
// 丢点时保持至少该角度。hold_angle 清除微分历史，离开 R1 首帧从 P 项恢复。
void update_steering(Steer& steer, Zebra& zebra, int stripe_row, const TrackResult& track,
                     int minimum_left = 0)
{
    if (minimum_left > 0)
    {
        constexpr int max_left = static_cast<int>(CAR_SERVO_MAX_ANGLE);
        static_assert(CAR_IN_MIN_LEFT > 0 && CAR_IN_MIN_LEFT <= max_left,
                      "IN 最小左转角必须大于 0 且不超过舵机限幅");
        static_assert(CAR_R1_MIN_LEFT > 0 && CAR_R1_MIN_LEFT <= max_left,
                      "R1 最小左转角必须大于 0 且不超过舵机限幅");
        const int left = track.valid
            ? static_cast<int>(std::lround(-CAR_ANGLE_PER_PIXEL * track.error_px))
            : steer.angle() - CAR_SERVO_CENTER;
        steer.hold_angle(CAR_SERVO_CENTER + std::clamp(left, minimum_left, max_left));
        return;
    }

    zebra.update(stripe_row, track);
    if (zebra.holding())
    {
        steer.hold_angle(zebra.angle());
    }
    else
    {
        steer.update(track);
        if (stripe_row < 0 && track.valid) zebra.remember(steer.angle());
    }
}

void draw_ipm_lines(cv::Mat& raw, cv::Mat& bird, const TrackContours& edges,
                    const ipm::Preview& path)
{
    bird.create(ipm::height, ipm::width, CV_8UC3);
    bird.setTo(0);
    const auto draw_edge = [&](const std::vector<EdgePoint>& chain, const ipm::Side& side,
                               cv::Vec3b color)
    {
        for (const auto& p : chain) raw.at<cv::Vec3b>(p.y, p.x) = color;
        for (const auto& p : side.points)
            bird.at<cv::Vec3b>(int(p.y), int(p.x)) = color;
    };
    draw_edge(edges.left, path.left, {0, 0, 255});
    draw_edge(edges.right, path.right, {255, 255, 0});
    for (int y = 0; y < ipm::height; ++y)
    {
        if (path.center[y] >= 0)
            bird.at<cv::Vec3b>(y, int(path.center[y])) = {0, 255, 0};
    }
    if (path.target.valid())
        cv::circle(bird, {int(path.target.x), int(path.target.y)}, 2, {0, 255, 255}, -1);
}

void build_ipm_map(const cv::Size& bird_size, cv::Mat& fixed_map, cv::Mat& interpolation)
{
    cv::Mat coordinates(bird_size, CV_32FC2);
    for (int y = 0; y < bird_size.height; ++y)
    {
        for (int x = 0; x < bird_size.width; ++x)
        {
            // 表内坐标单位为 1/16 像素，无效点 (-16,-16) 映射到黑色边界。
            const auto& point = ground_remap::pixels[y][x];
            coordinates.at<cv::Vec2f>(y, x) = cv::Vec2f(point.x / 16.f, point.y / 16.f);
        }
    }
    cv::convertMaps(coordinates, cv::Mat(), fixed_map, interpolation, CV_16SC2);
}
}

int app_run_ipm_preview(zf_device_uvc& camera, zf_device_ips200& display, IpmMode mode)
{
    const bool lines = mode != IpmMode::Image;
    ipm::Roundabout ring;
    RingYaw imu;
    const bool driving = mode == IpmMode::Drive;
    const bool follow = driving || mode == IpmMode::Follow;
    Steer steer;
    Zebra zebra;
    // Drive 持有识别器指针，退出时先停止电机线程再销毁识别器。
    std::unique_ptr<Pedestrian> pedestrian;
    Drive drive;
    if (follow && !steer.start()) return 1;
    if (driving)
    {
        // 脚本收到 Ctrl+C 或 SSH 断开时会向预览进程转发 SIGTERM。
        drive_exit.store(false);
        for (int signal : {SIGINT, SIGTERM, SIGHUP})
        {
            if (std::signal(signal, request_drive_exit) == SIG_ERR)
            {
                std::fputs("无法注册停车信号。\n", stderr);
                return 1;
            }
        }
        // 旧版目标 0 会选择开环。整车测试只允许正目标闭环。
        if (CAR_SPEED_TARGET_DEFAULT <= 0)
        {
            std::fputs("请设置正的闭环目标速度。\n", stderr);
            return 1;
        }
    }

    // 队友映射表以 160×120 原图标定，左右各裁 2 列、上下各裁 17 行。
    const cv::Size source_size(160, 120);
    const cv::Rect crop(2, 17, 156, 86);
    const cv::Size bird_size(ground_remap::width, ground_remap::height);
    cv::Mat fixed_map, interpolation, gray, binary, overlay;
    std::unique_ptr<ipm::Preview> path;
    TrackContours edges;
    TrackRow rows[CAR_IMG_H];
    TrackWidth widths[CAR_IMG_H] = {};
    if (lines) path = std::make_unique<ipm::Preview>();
    else build_ipm_map(bird_size, fixed_map, interpolation);

    constexpr int rotation = CAR_DISPLAY_ROTATION;
    const bool quarter_turn = rotation == 90 || rotation == 270;
    const int width = quarter_turn ? display.get_height() : display.get_width();
    const int height = quarter_turn ? display.get_width() : display.get_height();
    const int image_height = height - CAR_STATUS_HEIGHT;
    const double scale = std::min(double(width) / source_size.width,
                                  double(image_height) / (source_size.height + bird_size.height));
    const cv::Size top(cvRound(source_size.width * scale), cvRound(source_size.height * scale));
    const cv::Size bottom(cvRound(bird_size.width * scale), cvRound(bird_size.height * scale));
    const int top_y = (image_height - top.height - bottom.height) / 2;
    const int status_y = top_y + top.height;
    const cv::Rect raw_area((width - top.width) / 2, top_y, top.width, top.height);
    const cv::Rect bird_area((width - bottom.width) / 2, status_y + CAR_STATUS_HEIGHT,
                             bottom.width, bottom.height);
    cv::Mat canvas = cv::Mat::zeros(height, width, CV_16UC1);
    cv::Mat mask(CAR_STATUS_HEIGHT, width, CV_8UC1);
    cv::Mat bird, raw_resized, bird_resized, rotated;
    if (lines && CAR_IMU_ENABLE)
    {
        std::puts("IMU963RA 校零中，请保持车身静止 2 秒。");
        draw_status(canvas, mask, status_y, 4, "IMU: STILL 2s");
        show_to_ips(display, canvas, rotated, rotation);
        if (!imu.start()) std::fputs("IMU 不可用，使用 V6.1 视觉出环。\n", stderr);
        if (driving && drive_exit.load()) return 0;
        canvas.setTo(RGB565_BLACK);
    }
    draw_status(canvas, mask, status_y, 4, "IPM  FPS:--");
    if (driving)
    {
        if (CAR_PERSON_ENABLE) pedestrian = std::make_unique<Pedestrian>();
        std::printf("V7.1 俯视循迹，K2 启停，行人识别%s，普通路段和斑马线目标 %d。\n",
                    pedestrian ? "开启" : "关闭", CAR_SPEED_TARGET_DEFAULT);
    }
    else if (follow)
        std::puts("V7.1 左环联调：仅舵机，正偏差右转，负偏差左转。按 Ctrl+C 回中退出。");
    else if (lines)
        std::puts("V7.1 静止预览：上方原图扫线，下方俯视线。W 为直道全宽，0 表示样本不足。");
    else
        std::puts("静止预览：上方原图，下方俯视图。按 Ctrl+C 退出。");

    // 实测整轮帧率，包含采集、逆透视、缩放和刷屏。
    using Clock = std::chrono::steady_clock;
    auto start = Clock::now();
    int frames = 0, display_phase = 0;
    double fps = 0;
    bool drive_started = false;
    while ((!driving || !drive_exit.load()) && camera.wait_image_refresh() == 0)
    {
        const cv::Mat frame = camera.get_frame_mjpg();
        if (frame.size() != source_size || frame.type() != CV_8UC3)
        {
            std::fprintf(stderr, "标定需要 160×120 BGR 原图，实际为 %d×%d，%d 通道。\n",
                         frame.cols, frame.rows, frame.channels());
            return 1;
        }
        // 提交未画线的原图，等人时继续推理，只有新的无人结果才能恢复行驶。
        if (pedestrian) pedestrian->submit(frame);
        const auto yaw = imu.degrees();
        if (lines)
        {
            // 原图逐帧爬边，关闭学宽。仅使用边线点链计算 V2 的中线与误差。
            vision_make_binary(frame, gray, binary, CAR_IMG_W, CAR_IMG_H);
            // 八邻域会改写二值图，先在原图检测斑马线。
            const auto* pixels = gray.ptr<std::uint8_t>();
            auto* mask_data = binary.ptr<std::uint8_t>();
            const int stripe_row = zebra.detect(pixels, mask_data);
            TrackResult track = find_track(pixels, mask_data, CAR_IMG_W, CAR_IMG_H,
                                           rows, widths, nullptr, false, &edges);
            path->update(edges);
            // 三种模式共用相同选线逻辑，先补中线再把黄点传给舵机。
            const char* previous_stage = ring.label();
            const bool had_angle = ring.turn_degrees().has_value();
            ring.update(*path, stripe_row >= 0 || zebra.holding(), yaw);
            if (had_angle && ring.active() && !ring.turn_degrees())
                std::puts("本圈转角无效，改用 V6.1 视觉出环。");
            if (std::strcmp(previous_stage, ring.label()) != 0)
            {
                std::printf("环岛 %s -> %s", previous_stage, ring.label());
                if (const auto angle = ring.turn_degrees())
                {
                    std::printf(" A:%.1f", *angle);
                    if (std::strcmp(ring.label(), "OUT") == 0)
                        std::printf(" %s", *angle >= CAR_EXIT_ALIGN_DEG ? "转角到位" : "视觉确认");
                }
                std::puts("");
            }
            if (follow)
            {
                // 黄点给出前瞻偏差。IN 和 R1 丢点保持左舵，其他阶段沿用原丢线逻辑。
                track.valid = path->target.valid();
                track.error_px = track.valid ? path->target.x - ipm::axis : 0.f;
                if (const auto angle = ring.alignment_angle())
                    steer.hold_angle(*angle);
                else
                    update_steering(steer, zebra, stripe_row, track, ring.minimum_left());
                if (driving)
                {
                    // 首帧处理完成再开放 K2。设备故障退出后不自动重启电机。
                    if (!drive_started)
                    {
                        if (!drive.start(CAR_SPEED_TARGET_DEFAULT, 0, pedestrian.get(), &drive_exit))
                            return 1;
                        drive_started = true;
                    }
                    if (!drive.active()) return drive_exit.load() ? 0 : 1;
                    drive.update(steer.turn_ratio());
                }
            }
        }

        if (!lines || display_phase == 0)
        {
            if (lines)
            {
                frame.copyTo(overlay);
                draw_ipm_lines(overlay, bird, edges, *path);
                char error[16] = "--";
                if (path->target.valid())
                    std::snprintf(error, sizeof(error), "%+.1f", path->target.x - ipm::axis);
                char label[40];
                if (pedestrian && drive.waiting())
                {
                    const float p = pedestrian->probability();
                    if (p < 0) std::snprintf(label, sizeof(label), "WAIT P:--");
                    else std::snprintf(label, sizeof(label), "WAIT P:%.2f S:%d", p, steer.angle());
                }
                else if (const auto angle = ring.turn_degrees())
                {
                    const char* state = driving ? (drive.moving() ? "RUN" : "STP") : "TEST";
                    if (follow)
                        std::snprintf(label, sizeof(label), "%s %s A:%.0f S:%d",
                                      state, ring.label(), *angle, steer.angle());
                    else
                        std::snprintf(label, sizeof(label), "%s A:%.0f E:%s", ring.label(), *angle, error);
                }
                else if (mode == IpmMode::Lines && yaw && !ring.active())
                    std::snprintf(label, sizeof(label), "Yaw:%.1f E:%s", *yaw, error);
                else if (ring.active() && !zebra.holding())
                {
                    if (driving)
                        std::snprintf(label, sizeof(label), "%s %s E:%s S:%d",
                                      drive.moving() ? "RUN" : "STP", ring.label(), error, steer.angle());
                    else if (follow)
                        std::snprintf(label, sizeof(label), "%s E:%s S:%d", ring.label(), error, steer.angle());
                    else
                        std::snprintf(label, sizeof(label), "%s FPS:%.1f E:%s", ring.label(), fps, error);
                }
                else if (driving)
                    std::snprintf(label, sizeof(label), "%s E:%s S:%d",
                                  drive.moving() ? "RUN" : "STP",
                                  zebra.holding() ? "HOLD" : error, steer.angle());
                else if (follow)
                    std::snprintf(label, sizeof(label), "F:%.0f E:%s S:%d",
                                  fps, zebra.holding() ? "HOLD" : error, steer.angle());
                else
                    std::snprintf(label, sizeof(label), "FPS:%.1f E:%s", fps, error);
                canvas.rowRange(status_y, status_y + CAR_STATUS_HEIGHT).setTo(RGB565_BLACK);
                draw_status(canvas, mask, status_y, 4, label);
                display_phase = ipm::display_every;
            }
            else
            {
                cv::remap(frame(crop), bird, fixed_map, interpolation, cv::INTER_LINEAR,
                          cv::BORDER_CONSTANT, cv::Scalar::all(0));
            }
            draw_ipm_image(lines ? overlay : frame, canvas, raw_area, raw_resized);
            draw_ipm_image(bird, canvas, bird_area, bird_resized);
            show_to_ips(display, canvas, rotated, rotation);
        }
        if (lines) --display_phase;

        ++frames;
        const auto now = Clock::now();
        const double elapsed = std::chrono::duration<double>(now - start).count();
        if (elapsed >= 1.0)
        {
            fps = frames / elapsed;
            if (lines)
            {
                std::printf("V7.1 %s ", ring.label());
                if (const auto angle = ring.turn_degrees()) std::printf("A:%.1f ", *angle);
                else if (yaw) std::printf("Yaw:%.1f ", *yaw);
                else std::printf("IMU:OFF ");
            }
            if (follow)
            {
                if (driving)
                {
                    const char* state = drive.waiting() ? "WAIT" : (drive.moving() ? "RUN" : "STP");
                    std::printf("%s VL:%d VR:%d ", state, drive.left_count(), drive.right_count());
                    if (pedestrian) std::printf("P:%.3f ", pedestrian->probability());
                }
                std::printf("FPS:%.1f W:%.1f S:%d ", fps, path->measured_width, steer.angle());
                if (zebra.holding()) std::puts("斑马线保持");
                else if (path->target.valid()) std::printf("E:%+.1f\n", path->target.x - ipm::axis);
                else std::puts("E:--");
            }
            else if (lines)
            {
                std::printf("FPS:%.1f W:%.1f px\n", fps, path->measured_width);
            }
            else
            {
                char status[32];
                std::snprintf(status, sizeof(status), "IPM  FPS:%.1f", fps);
                canvas.rowRange(status_y, status_y + CAR_STATUS_HEIGHT).setTo(RGB565_BLACK);
                draw_status(canvas, mask, status_y, 4, status);
                std::puts(status);
            }
            frames = 0;
            start = now;
        }
    }
    if (driving && drive_exit.load()) return 0;
    std::fputs("俯视模式结束，摄像头取图失败。\n", stderr);
    return 1;
}

/*
 * ========== app_run_track_preview ==========
 * 取图 → 黄填 → 搜边（开机自动学宽）→ 舵机/电机 → 刷屏
 */
int app_run_track_preview(zf_device_uvc& camera, zf_device_ips200& display)
{
    const int rotation = CAR_DISPLAY_ROTATION;
    const int status_height = CAR_STATUS_HEIGHT;

    const bool quarter_turn = (rotation == 90 || rotation == 270);
    const int canvas_width = quarter_turn ? display.get_height() : display.get_width();
    const int canvas_height = quarter_turn ? display.get_width() : display.get_height();

    const double scale = std::min(
        static_cast<double>(canvas_width) / CAR_IMG_W,
        static_cast<double>(canvas_height - status_height) / CAR_IMG_H);
    const cv::Size draw_size(static_cast<int>(CAR_IMG_W * scale),
                             static_cast<int>(CAR_IMG_H * scale));
    const cv::Rect image_area((canvas_width - draw_size.width) / 2,
                              (canvas_height - status_height - draw_size.height) / 2,
                              draw_size.width, draw_size.height);

    cv::Mat canvas(canvas_height, canvas_width, CV_16UC1);
    cv::Mat preview(CAR_IMG_H, CAR_IMG_W, CV_16UC1);
    cv::Mat status_mask(status_height, canvas_width, CV_8UC1);
    cv::Mat rotated;
    cv::Mat preview_gray;
    cv::Mat track_gray;
    cv::Mat binary;
    cv::Mat roadside;
    YellowFill yellow_fill;
    Zebra zebra;
    TrackRow rows[CAR_IMG_H];
    TrackContours contours;  // 跨帧复用点链缓冲
    TrackWidth widths[CAR_IMG_H] = {};  // 跨帧保留学宽

    Steer steer;
    Pedestrian pedestrian;  // 先创建，确保电机线程先退出
    Drive drive;
    const bool steer_on = steer.start();
    const bool drive_on = drive.start(CAR_SPEED_TARGET_DEFAULT, 0, &pedestrian);

    std::printf("循迹：旋转 %d 放大 %.1fx；舵机 %s；电机 %s；黄填 %s。\n",
                rotation, scale,
                steer_on ? "开" : "关",
                drive_on ? "开" : "关",
                CAR_YELLOW_FILL ? "开" : "关");
    std::puts("学宽：开机后摆正直道，看 C: 上涨后再按 KEY2 起步。");

    canvas.setTo(RGB565_BLACK);

    while (camera.wait_image_refresh() == 0)
    {
        const cv::Mat frame = camera.get_frame_mjpg();
        pedestrian.submit(frame);  // 使用未画线的彩色原帧，停车时也继续识别

        yellow_fill.process(frame, preview_gray, track_gray, roadside,
                            CAR_IMG_W, CAR_IMG_H);
        vision_binarize(track_gray, binary);

        const int stripe_row = zebra.detect(track_gray.ptr<std::uint8_t>(), binary.ptr<std::uint8_t>());
        // 发现条纹就冻结学宽，保留正常搜边结果用于判断何时恢复。
        const TrackResult track = find_track(
            track_gray.ptr<std::uint8_t>(),
            binary.ptr<std::uint8_t>(),
            CAR_IMG_W, CAR_IMG_H,
            rows, widths,
            roadside.empty() ? nullptr : roadside.ptr<std::uint8_t>(),
            stripe_row < 0 && !zebra.holding(), &contours);

        update_steering(steer, zebra, stripe_row, track);
        const bool zebra_visible = stripe_row >= 0 || zebra.holding();
        drive.update(steer.turn_ratio());

        // #region agent log
        {
            static int dbg_frame = 0;
            if (drive.moving() && (++dbg_frame % 10) == 0)
            {
                if (FILE* f = std::fopen("/tmp/debug-967624.log", "a"))
                {
                    std::fprintf(
                        f,
                        "{\"sessionId\":\"967624\",\"runId\":\"turn-pre\",\"hypothesisId\":\"A\","
                        "\"location\":\"app_preview.cpp:loop\",\"message\":\"steer cmd\","
                        "\"timestamp\":%lld,\"data\":{\"valid\":%d,\"err\":%.2f,\"R\":%d,"
                        "\"angle\":%d,\"tr\":%.3f}}\n",
                        static_cast<long long>(
                            std::chrono::duration_cast<std::chrono::milliseconds>(
                                std::chrono::system_clock::now().time_since_epoch())
                                .count()),
                        track.valid ? 1 : 0, track.error_px, track.valid_rows,
                        steer.angle(), steer.turn_ratio());
                    std::fclose(f);
                }
            }
        }
        // #endregion

        vision_fill_gray_preview(preview_gray.ptr<std::uint8_t>(),
                                 preview.ptr<std::uint16_t>(),
                                 CAR_IMG_W, CAR_IMG_H);
        // 停车对准时，在预览图下半部分标出摄像头画面中心。
        if (!drive.moving())
        {
            const int center_x = CAR_IMG_W / 2;
            for (int y = CAR_IMG_H / 2; y < CAR_IMG_H; y += 8)
            {
                cv::line(preview,
                         cv::Point(center_x, y),
                         cv::Point(center_x, std::min(y + 3, CAR_IMG_H - 1)),
                         cv::Scalar(RGB565_YELLOW), 1, cv::LINE_8);
            }
        }
        // 先画完整轮廓，再叠加逐行中线。断段之间不连线。
        for (const auto& point : contours.left)
            preview.at<std::uint16_t>(point.y, point.x) = RGB565_RED;
        for (const auto& point : contours.right)
            preview.at<std::uint16_t>(point.y, point.x) = RGB565_CYAN;
        vision_draw_track(preview.ptr<std::uint16_t>(),
                          CAR_IMG_W, CAR_IMG_H, rows);

        cv::resize(preview, canvas(image_area), draw_size, 0, 0, cv::INTER_NEAREST);

        char status[64];
        // C=已学宽行数；Si=半宽补行；未学够时显示 LRN
        const bool learning = track.learned_rows < CAR_MIN_PATH_ROWS;
        std::snprintf(status, sizeof(status), "R:%d C:%d Si:%d %s %s",
                      track.valid_rows, track.learned_rows, track.single_rows,
                      learning ? "LRN" : (track.valid ? "OK" : "NO"),
                      drive.moving() ? "RUN" : "STP");

        if (zebra_visible)
        {
            std::snprintf(status, sizeof(status), "%s S:%d %s", zebra.label(),
                          steer.angle(), drive.moving() ? "RUN" : "STP");
        }
        static int status_div = 0;
        if (status_div == 0)
        {
            const int status_y = image_area.br().y;
            canvas.rowRange(status_y, status_y + status_height).setTo(RGB565_BLACK);
            // 停车时显示对准数据，起步后继续使用原状态栏。
            char align_status[48];
            const char* screen_status = status;
            if (!drive.moving() && !zebra_visible && !pedestrian.waiting())
            {
                if (track.valid)
                {
                    std::snprintf(align_status, sizeof(align_status), "E:%+.1f S:%d C:%d",
                                  track.error_px, steer.angle(), track.learned_rows);
                }
                else
                {
                    std::snprintf(align_status, sizeof(align_status), "E:-- S:%d C:%d",
                                  steer.angle(), track.learned_rows);
                }
                screen_status = align_status;
            }
            else if (CAR_PERSON_ENABLE)
            {
                const float p = pedestrian.probability();
                const char* phase = pedestrian.waiting() ? "WAIT" :
                    (zebra_visible ? zebra.label() : (drive.moving() ? "RUN" : "STP"));
                if (p < 0) std::snprintf(align_status, sizeof(align_status), "WAIT P:--");
                else std::snprintf(align_status, sizeof(align_status), "%s P:%.2f S:%d",
                                   phase, p, steer.angle());
                screen_status = align_status;
            }
            draw_status(canvas, status_mask, status_y, image_area.x + 4, screen_status);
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
            if (CAR_PERSON_ENABLE)
                std::printf("%s %s P:%.3f E:%+.1f S:%d\n", status,
                            pedestrian.waiting() ? "WAIT" : "CLEAR", pedestrian.probability(),
                            track.error_px, steer.angle());
            else
                std::puts(status);
            std::fflush(stdout);
        }
    }

    drive.stop();
    steer.stop();
    canvas.setTo(RGB565_BLACK);
    draw_status(canvas, status_mask, image_area.br().y, image_area.x + 4, "CAMERA LOST");
    show_to_ips(display, canvas, rotated, rotation);
    std::fputs("摄像头断了。\n", stderr);
    return 1;
}
