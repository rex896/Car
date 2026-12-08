#include <cstdio>

#include "car_config.h"
#include "drive.hpp"
#include "steer.hpp"
#include "track.hpp"

// 自学空工程：库与编译已就绪。业务按阶段自己写。
// 对照：/home/rex/loongson-virtual-car
// 阶段2 只看线 → 3 舵机 → 4 开环 → 5 闭环差速 → 6 黄线/学宽/单边

int main(int /*argc*/, char** /*argv*/)
{
    std::puts("loongson-track：骨架编译通过。请按阶段实现 track / steer / drive。");
    std::printf("参数备忘：舵机中位 %d，默认速度 %d，图 %dx%d\n",
                CAR_SERVO_CENTER, CAR_SPEED_TARGET_DEFAULT, CAR_IMG_W, CAR_IMG_H);

    // 主循环目标形态（单线程，不要再开 Servo/Motor worker）：
    //
    //   初始化摄像头、屏幕；（阶段3+）Steer::start；（阶段4+）Drive::start
    //   while (取到新图) {
    //       灰度 /（阶段6）黄线处理 / 二值化
    //       TrackResult t = find_track(...)
    //       int angle = steer.update(t)          // 阶段3
    //       drive.update(有帧, steer.turn_ratio()) // 阶段4+
    //       IPS200 画边线与状态
    //   }
    //
    TrackRow rows[CAR_IMG_H]{};
    TrackWidth widths[CAR_IMG_H]{};
    (void)rows;
    (void)widths;
    Steer steer;
    Drive drive;
    (void)steer;
    (void)drive;

    return 0;
}
