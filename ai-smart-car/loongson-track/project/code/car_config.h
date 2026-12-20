#pragma once

// 本车参数集中放这里。数值先抄自 loongson-virtual-car 已验证版本，跑通后再改。

// ----- 图像 -----
#define CAR_IMG_W                 160
#define CAR_IMG_H                 120
// 搜边/学宽行带（120 行画面）：FAR=爬边最远行；NEAR=学宽近界，转向从 NEAR 下一行起
// 画面干净时 FAR 可到 0，从上扫到近端；噪声大再抬高
#define CAR_TRACK_FAR_PCT         0
// 转向/前瞻从这行%往下用；越小看得越远（70≈第85行起，50≈第61行起）
#define CAR_TRACK_NEAR_PCT        50
#define CAR_STEER_PREVIEW_GAIN    0.7f  // 弯道前瞻：近端前半-后半中线差的增益；直道≈0
#define CAR_MIN_PATH_ROWS         8
// 二值化前：赛道偏黑时加大 C / 模糊核；边糊了就减小
#define CAR_THRESH_BLOCK          21    // 自适应邻域，必须奇数
#define CAR_THRESH_C              8     // 越大越容易变白
#define CAR_GRAY_BLUR_KSIZE       3     // 灰度模糊核 3/5；0=关

// ----- 直道斑马线，图像坐标从上往下增大 -----
#define CAR_ZEBRA_STRIPES         3     // 每行至少 3 根完整黑条（6 次跳变）
#define CAR_ZEBRA_ROWS            4     // 连续符合的行数
#define CAR_ZEBRA_NEAR_ROW        95    // 条纹到过此行后，双边不足时延长恢复确认
#define CAR_ZEBRA_CLEAR_FRAMES    3     // 退出前连续确认的无条纹帧数

// ----- 全程行人识别，与斑马线转向独立 -----
#define CAR_PERSON_ENABLE         1     // 0 关闭推理和自动停车，1 开启
#define CAR_PERSON_GRAY           1     // 1 灰度复制到三通道，0 使用原始彩色 RGB
#define CAR_PERSON_THRESHOLD      0.90f // 有人概率达到阈值时停车
#define CAR_PERSON_CLEAR_FRAMES   3     // 连续无人推理次数，达到后允许恢复

// ----- 黄框填蓝底（1=开，0=整模块跳过）-----
#define CAR_YELLOW_FILL           0
// HSV 抄旧车；现场偏色再调
#define CAR_HSV_BLUE_H_MIN        82
#define CAR_HSV_BLUE_H_MAX        135
#define CAR_HSV_BLUE_S_MIN        35
#define CAR_HSV_BLUE_V_MIN        25
#define CAR_HSV_BLUE_SAMPLE_S_MIN 90    // 取亮度时要求更“蓝”
#define CAR_HSV_YELLOW_H_MIN      16
#define CAR_HSV_YELLOW_H_MAX      40
#define CAR_HSV_YELLOW_S_MIN      100
#define CAR_HSV_YELLOW_V_MIN      70

// ----- 车载屏显示（只影响 IPS，不改搜边坐标系）-----
#define CAR_DISPLAY_ROTATION      180     // 0/90/180/270；先改 0 测帧率，看着倒再改回 180
#define CAR_STATUS_HEIGHT         24    // 画面下方状态栏高度（屏幕像素）
#define CAR_STATUS_EVERY_N        5     // 状态字每 N 帧重画一次（省 putText）

// ----- 舵机（龙芯 PWM2，实车需 50Hz，可用 servo_test.sh）-----
#define CAR_SERVO_CENTER          88
#define CAR_SERVO_MAX_ANGLE       13.0f   // 相对中位限幅 → 75-101
#define CAR_ANGLE_PER_PIXEL       0.3f
#define CAR_SERVO_KD              0.06f
#define CAR_IN_OPEN_ROW           32      // RDY 判第二个开口的起算行，俯视图行号越大，入环越晚
#define CAR_IN_MIN_LEFT           10      // 确认 IN 当帧开始左转，最小左偏角（度），88 + 10 = 98
#define CAR_R1_MIN_LEFT           13      // 整圈 R1 左打满（88 + 13 = 101），进入 OUT 后恢复跟线
// 中线偏右（error>0）→ 舵机角度减小（右转）

// ----- IMU963RA 辅助左环，角度从切入 IN 的车头方向开始累计 -----
#define CAR_IMU_ENABLE            1      // 0 使用 V6.1 纯视觉出环，1 启动静止校零
#define CAR_EXIT_SEARCH_DEG       320    // 达到此左转角后，允许右直边确认出口
#define CAR_EXIT_ALIGN_DEG        330    // 视觉漏判时提前解除满舵，补偿车头转动惯性

// ----- 电机 HIP4082：1=左 2=右；编码器符号左+ 右- -----
#define CAR_DUTY_PERCENT          40
#define CAR_SPEED_TARGET_DEFAULT  200 // 普通路段和斑马线共用，编码器计数 / 约 10 ms
#define CAR_SPEED_KP              0.2f
#define CAR_SPEED_KI              0.02f
#define CAR_DIFF_ENABLE           0       // 0 左右同目标速度、各自闭环，1 按舵角差速
// |turn_ratio| 小于此值：两轮同速；超过后从 0 线性拉到满差速
// 0.3 ≈ 舵偏 0.3×13≈4° 才开始差速，压直道小摆
#define CAR_DIFF_DEADZONE         0.5f
#define CAR_ENCODER_LEFT_SIGN     (+1)
#define CAR_ENCODER_RIGHT_SIGN    (-1)
#define CAR_FRAME_TIMEOUT_MS      300

#define CAR_KEY2_PATH             "/dev/zf_gpio_key_2"  // 电机启停
// 学宽：开机后直道自动学（不依赖 KEY1）
