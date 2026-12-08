#pragma once

// 本车参数集中放这里。数值先抄自 loongson-virtual-car 已验证版本，跑通后再改。

// ----- 图像 -----
#define CAR_IMG_W                 160
#define CAR_IMG_H                 120
// 搜边/学宽行带（120 行画面）：远 54、近 84；转向从 85 行起
#define CAR_TRACK_FAR_PCT         45
#define CAR_TRACK_NEAR_PCT        70
#define CAR_STEER_PREVIEW_GAIN    1.5f
#define CAR_MIN_PATH_ROWS         8

// ----- 舵机（龙芯 PWM2，实车需 50Hz，可用 servo_test.sh）-----
#define CAR_SERVO_CENTER          88
#define CAR_SERVO_MAX_ANGLE       10.0f   // 相对中位限幅 → 约 78～98
#define CAR_ANGLE_PER_PIXEL       0.3f
#define CAR_SERVO_KD              0.02f
// 中线偏右（error>0）→ 舵机角度减小（右转）

// ----- 电机 HIP4082：1=左 2=右；编码器符号左+ 右- -----
#define CAR_DUTY_PERCENT          40
#define CAR_SPEED_TARGET_DEFAULT  400     // 计数 / 约 10ms
#define CAR_SPEED_KP              0.2f
#define CAR_SPEED_KI              0.02f
#define CAR_ENCODER_LEFT_SIGN     (+1)
#define CAR_ENCODER_RIGHT_SIGN    (-1)
#define CAR_FRAME_TIMEOUT_MS      300

#define CAR_KEY2_PATH             "/dev/zf_gpio_key_2"
