#pragma once

#include "zf_device_ips200_fb.hpp"
#include "zf_device_uvc.hpp"

/*
 * ========== 模块：app_preview（阶段2 循迹预览）==========
 * 把「取图 → vision → find_track → 画线 → 刷屏」收在这里。
 * main 里初始化好摄像头/屏幕后，调用 app_run_track_preview 即可。
 * 返回值：正常死循环不返回；摄像头断开返回 1。
 */
int app_run_track_preview(zf_device_uvc& camera, zf_device_ips200& display);

// 前三种模式分别用于原图对照、边线预览、舵机联调。仅 Drive 模式接管电机。
enum class IpmMode { Image, Lines, Follow, Drive };
int app_run_ipm_preview(zf_device_uvc& camera, zf_device_ips200& display, IpmMode mode);
