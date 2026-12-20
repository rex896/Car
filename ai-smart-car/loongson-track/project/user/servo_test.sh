#!/bin/sh
set -eu

angle=88
preview_pid=
preview_mode=
preview=/root/rex-track-preview
case "${1:-}" in
    # 单独部署联调程序，避免旧版忽略新参数后进入常规电机流程。
    --ipm-drive) preview_mode=--ipm-drive; preview=/root/rex-ipm-v4 ;;
    --ipm-follow) preview_mode=--ipm-follow; preview=/root/rex-ipm-v3 ;;
    --follow) preview_mode=--steer ;;
    --drive) preview_mode=--drive ;;
esac
if [ -n "$preview_mode" ]; then
    shift
    if [ "$preview_mode" = --ipm-drive ] && [ "$#" -ne 0 ]; then
        printf '%s\n' 'V4 速度由 car_config.h 设置，请直接用 --ipm-drive。' >&2
        exit 2
    fi
    if [ ! -x "$preview" ]; then
        printf '请先把对应程序上传到 %s。\n' "$preview" >&2
        exit 1
    fi
else
    angle=${1:-88}
    case "$angle" in
        7[5-9]|8[0-9]|9[0-9]|100|101) ;;
        *)
            printf '%s\n' '用法：sh rex-servo-test.sh [75..101] 或 --ipm-drive、--ipm-follow、--follow、--drive' >&2
            exit 2
            ;;
    esac
    if [ "$#" -gt 1 ]; then
        printf '%s\n' '只接受一个测试角度。' >&2
        exit 2
    fi
fi

driver=/sys/bus/platform/drivers/zf_driver_pwm
servo=zf_pwm_servo_1
servo_device=/dev/zf_pwm_servo_1
chip=/sys/class/pwm/pwmchip2
expected_chip=/sys/devices/platform/soc/1611b020.pwm/pwm/pwmchip2
channel="$chip/pwm0"
lock=/tmp/rex-servo-test.lock
# 单位为纳秒：20 ms 周期对应旧舵机使用的 50 Hz，88 对应约 1.48 ms。
period_ns=20000000
center_ns=1477778
pulse_ns=$((500000 + (angle * 1000000 + 45) / 90))
holding=0

write_control()
{
    printf '%s\n' "$2" > "$1"
}

restore()
{
    status=$?
    trap - EXIT
    trap '' HUP INT TERM
    if [ -n "$preview_pid" ]; then
        kill -TERM "$preview_pid" 2>/dev/null || :
        wait "$preview_pid" || :
    fi
    if [ ! -e "$driver/$servo" ]; then
        if [ -d "$channel" ]; then
            if [ "$holding" -eq 1 ]; then
                if write_control "$channel/duty_cycle" "$center_ns"; then
                    sleep 1
                else
                    status=1
                fi
            fi
            write_control "$channel/enable" 0 || status=1
            write_control "$chip/unexport" 0 || status=1
        fi
        if write_control "$driver/bind" "$servo" && [ -e "$driver/$servo" ]; then
            printf '%s\n' '舵机原驱动已恢复。'
        else
            printf '%s\n' '舵机驱动恢复失败，请重启核心板后再试。' >&2
            status=1
        fi
    fi
    rmdir "$lock" || status=1
    exit "$status"
}

if [ "$(readlink -f "$chip")" != "$expected_chip" ] ||
   [ ! -c "$servo_device" ] || [ ! -e "$driver/$servo" ] || [ -e "$channel" ]; then
    printf '%s\n' '未找到预期的龙芯舵机通道，或通道正在使用。' >&2
    exit 1
fi
if ! command -v fuser >/dev/null 2>&1; then
    printf '%s\n' '无法检查舵机设备是否正在使用。' >&2
    exit 1
fi
if fuser -s "$servo_device" || ! mkdir "$lock"; then
    printf '%s\n' '舵机通道正在使用，请先停止舵机程序。' >&2
    exit 1
fi
trap restore EXIT
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM

# 只临时接管舵机这一条 PWM，沿用逐飞驱动的极性。
write_control "$driver/unbind" "$servo"
write_control "$chip/export" 0
write_control "$channel/enable" 0
write_control "$channel/duty_cycle" 0
write_control "$channel/period" "$period_ns"
write_control "$channel/polarity" inversed
write_control "$channel/duty_cycle" "$center_ns"
if [ "$(cat "$channel/period")" != "$period_ns" ] ||
   [ "$(cat "$channel/duty_cycle")" != "$center_ns" ] ||
   [ "$(cat "$channel/polarity")" != inversed ]; then
    printf '%s\n' '舵机 PWM 参数回读不一致。' >&2
    exit 1
fi
write_control "$channel/enable" 1
holding=1

printf '50 Hz，中位 88，脉宽 %s ns。\n' "$center_ns"
if [ -n "$preview_mode" ]; then
    "$preview" "$preview_mode" "$@" &
    preview_pid=$!
    result=0
    wait "$preview_pid" || result=$?
    preview_pid=
    exit "$result"
fi
if [ "$angle" -ne 88 ]; then
    sleep 1
    write_control "$channel/duty_cycle" "$pulse_ns"
    printf '测试角度 %s，脉宽 %s ns。\n' "$angle" "$pulse_ns"
fi
sleep 2
