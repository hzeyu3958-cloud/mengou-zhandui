#!/bin/sh
# 零依赖发送：不需要 python3，也不需要 pyserial
# 只用 sh + stty + printf，直写串口设备
#
# 用法：
#   sudo sh raw_send.sh <PWM> [通道] [时间ms]
#
#   PWM   500-2500，1500 居中，1600/1400 是两侧小角度
#   通道  默认 000（24 路板丝印 S0），S1 就是 001
#   时间  默认 800ms
#
# 例：
#   sudo sh raw_send.sh 1500
#   sudo sh raw_send.sh 1600
#   sudo sh raw_send.sh 1200 000 800
#
# 换端口：
#   sudo PORT=/dev/ttyUSB0 sh raw_send.sh 1500
set -eu

PORT=${PORT:-/dev/ttyS1}
PWM=${1:-}
SID=${2:-000}
T=${3:-800}

if [ -z "$PWM" ]; then
    echo "用法: sudo sh raw_send.sh <PWM 500-2500> [通道] [时间ms]" >&2
    exit 1
fi

if [ ! -e "$PORT" ]; then
    echo "[FAIL] 串口不存在: $PORT" >&2
    exit 1
fi

# 关键：raw + 关硬件流控，漏一项指令就发不出去
stty -F "$PORT" 115200 cs8 -cstopb -parenb -crtscts clocal raw

printf '#%sP%sT%s!' "$SID" "$PWM" "$T" > "$PORT"

printf 'sent: #%sP%sT%s! -> %s\n' "$SID" "$PWM" "$T" "$PORT"
