#include "vision.hpp"

#include "car_config.h"
#include "zf_common_font.hpp"  // RGB565_RED / CYAN / GREEN

/*
 * ========== vision_gray_to_rgb565 ==========
 * 灰度 1 字节(0~255) → 屏幕像素 RGB565(16 位)。
 * 把亮度拆进 R5/G6/B5 三个通道，灰越亮屏上越白。
 */
std::uint16_t vision_gray_to_rgb565(std::uint8_t gray)
{
    return static_cast<std::uint16_t>(((gray & 0xf8) << 8) |  // 高 5 位 → 红
                                      ((gray & 0xfc) << 3) |  // 高 6 位 → 绿
                                      (gray >> 3));           // 高 5 位 → 蓝
}

/*
 * ========== vision_make_binary ==========
 * 摄像头一帧 → 固定尺寸灰度 + 0/1 二值图，给 find_track 用。
 * frame : 输入（只读）
 * gray  : 输出灰度
 * binary: 输出二值，白=1 黑=0
 * out_w/out_h : 目标宽高，例如 160x120
 */
void vision_make_binary(const cv::Mat& frame, cv::Mat& gray, cv::Mat& binary,
                        int out_w, int out_h)
{
    // 1) 变成单通道灰度
    if (frame.channels() == 1)
    {
        gray = frame;  // 已经是灰，直接用
    }
    else
    {
        cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);  // 彩图转灰
    }

    // 2) 缩放到统一尺寸（缩小用 AREA 更合适）
    if (gray.cols != out_w || gray.rows != out_h)
    {
        cv::resize(gray, gray, cv::Size(out_w, out_h), 0, 0, cv::INTER_AREA);
    }

    // 3) 模糊 + 二值
    vision_binarize(gray, binary);
}

/*
 * ========== vision_binarize ==========
 * 对已对齐尺寸的灰度做模糊和自适应阈值（会改 gray）。
 */
void vision_binarize(cv::Mat& gray, cv::Mat& binary)
{
#if CAR_GRAY_BLUR_KSIZE >= 3
    cv::GaussianBlur(gray, gray,
                     cv::Size(CAR_GRAY_BLUR_KSIZE, CAR_GRAY_BLUR_KSIZE), 0);
#endif
    cv::adaptiveThreshold(gray, binary, 1,
                          cv::ADAPTIVE_THRESH_MEAN_C, cv::THRESH_BINARY,
                          CAR_THRESH_BLOCK, CAR_THRESH_C);
}

/*
 * ========== vision_fill_gray_preview ==========
 * 把灰度图逐像素转成 RGB565，铺到预览缓冲（屏上的灰底）。
 * gray/preview 都是一维数组：下标 i = y*width + x
 * main 里这样取指针：gray.ptr<uint8_t>()、preview.ptr<uint16_t>()
 */
void vision_fill_gray_preview(const std::uint8_t* gray, std::uint16_t* preview,
                              int width, int height)
{
    const int n = width * height;  // 总像素数
    for (int i = 0; i < n; ++i)
    {
        preview[i] = vision_gray_to_rgb565(gray[i]);
    }
}

/*
 * ========== vision_draw_track ==========
 * 在预览图上画搜边结果：左红、右青、中绿。
 * rows[y].* == -1 表示这行没边，跳过；并检查 x 不越界。
 */
void vision_draw_track(std::uint16_t* preview, int width, int height,
                       const TrackRow* rows)
{
    for (int y = 0; y < height; ++y)
    {
        std::uint16_t* line = preview + y * width;  // 第 y 行首地址

        if (rows[y].left >= 0 && rows[y].left < width)
        {
            line[rows[y].left] = RGB565_RED;    // 左边
        }
        if (rows[y].right >= 0 && rows[y].right < width)
        {
            line[rows[y].right] = RGB565_CYAN;  // 右边
        }
        if (rows[y].center >= 0 && rows[y].center < width)
        {
            line[rows[y].center] = RGB565_GREEN;  // 中线
        }
    }
}
