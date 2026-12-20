/*********************************************************************************************************************
* LS2K0300 Opensourec Library 即（LS2K0300 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 本文件在开源库 UVC+IPS200 例程基础上保留入口结构；
* 循迹预览逻辑放在 project/code/app_preview.*，需要时在下方开关打开即可。
********************************************************************************************************************/

#include "zf_common_headfile.hpp"

#include "app_preview.hpp"
#include <cstdio>
#include <cstring>

// 0 = 开源库原样：灰/彩图交替显示
// 1 = 跑我们的循迹预览（vision + track 画边线）
#define RUN_TRACK_PREVIEW 1

zf_device_ips200 ips200;  // 2 寸 IPS 屏幕
zf_device_uvc uvc_dev;    // UVC 摄像头
uint16 count = 0;         // 帧计数（例程里用来切换显示模式）
uint8 show_flag = 0;      // 0 灰度，1 彩色

int main(int argc, char** argv)
{
    // 初始化屏幕（帧缓冲路径 FB_PATH，一般是 /dev/fb0）
    ips200.init(FB_PATH);

    // 初始化摄像头；失败直接退出
    if (uvc_dev.init(UVC_PATH) < 0)
    {
        return -1;
    }

    // 俯视模式独立运行。只有 --ipm-drive 初始化电机，按 K2 后才起步。
    if (argc > 1 && std::strncmp(argv[1], "--ipm-", 6) == 0)
    {
        if (std::strcmp(argv[1], "--ipm-preview") == 0)
            return app_run_ipm_preview(uvc_dev, ips200, IpmMode::Image);
        if (std::strcmp(argv[1], "--ipm-lines") == 0)
            return app_run_ipm_preview(uvc_dev, ips200, IpmMode::Lines);
        if (std::strcmp(argv[1], "--ipm-follow") == 0)
            return app_run_ipm_preview(uvc_dev, ips200, IpmMode::Follow);
        if (std::strcmp(argv[1], "--ipm-drive") == 0)
            return app_run_ipm_preview(uvc_dev, ips200, IpmMode::Drive);
        std::fputs("未知俯视模式，请检查启动参数。\n", stderr);
        return 2;
    }

#if RUN_TRACK_PREVIEW
    // ----- 阶段2：循迹预览（实现都在 app_preview 模块）-----
    // 以后加舵机/电机，也可以同样在 code/ 新建模块，再在这里加一行调用。
    return app_run_track_preview(uvc_dev, ips200);
#else
    // ----- 开源库原例程主循环：灰图 / 彩图每 200 帧切换 -----
    while (1)
    {
        if (uvc_dev.wait_image_refresh() == 0)
        {
            if (count++ >= 200)
            {
                show_flag = !show_flag;
                count = 0;
            }

            if (show_flag)
            {
                uint16* rgb_image = uvc_dev.get_rgb_image_ptr();
                if (NULL != rgb_image)
                {
                    ips200.displayimage_rgb565(rgb_image, UVC_WIDTH, UVC_HEIGHT);
                }
            }
            else
            {
                uint8* gray_image = uvc_dev.get_gray_image_ptr();
                if (NULL != gray_image)
                {
                    ips200.displayimage_gray(gray_image, UVC_WIDTH, UVC_HEIGHT);
                }
            }
        }
        system_delay_ms(10);
    }
    return 0;
#endif
}
