#!/bin/bash
# 被抬起哪侧手臂，就转向那侧 + 抬头20° + 四眉全抬 -> 好奇眉 -> 嘴开合6次(同侧耳朵甩4~5下) -> 5s后回中。
#
# 帧写法参考已验证的八通道增量脚本：每帧只给要改的通道，其余沿用上段目标，
# 所以头转过去之后会一直保持，不会被后续眉毛/嘴巴动作带回去。
#
# 用法: ./curious_look.sh left|right
#       DRY=1 ./curious_look.sh left     # 只打印帧，不开串口、不动舵机
#
# 通道（与参考代码一致）:
#   H=颈俯仰(8)  P=颈旋转(16)  E=左耳(通道5)  X=右耳(通道24)
#   G=左外眉(7)  F=左内眉(6)   S=右外眉(19)  W=右内眉(23)  M=下颌(13)
# 标定: 90° = 1400us, 每度 10us
# 眉毛方向: 外眉 G/S 角度小=抬高; 内眉 F/W 角度大=抬高
set -euo pipefail

SIDE=${1:-left}
DRY=${DRY:-0}
PORT=${PORT:-/dev/ttyS1}

# 舵机是先加速后减速的梯形曲线：给的时间必须够走完整个行程，
# 否则没到位就被下一帧接管，看起来只是轻微抽动而不是真的开合。
# 参考：耳朵 30° 行程用 180ms；嘴巴 70° 行程要按比例放大。
POSE_MS=${POSE_MS:-700}    # 颈部转 40° + 四眉满行程
BROW_MS=${BROW_MS:-350}    # 眉毛换形（60~90° 行程）
MOUTH_MS=${MOUTH_MS:-300}  # 嘴开/合单程 50° 行程（与耳朵 30°/180ms 同速率）
GUARD_MS=${GUARD_MS:-20}   # 每段衔接余量
HOLD_TOTAL_MS=${HOLD_TOTAL_MS:-5000}   # 回中前的最短总时长

# 耳朵甩动（2026-12-07 新增）：与嘴开合共用同一帧下发，不额外占用时间，
# 动作总长仍约 5.6s，所以 arm_look 的冷却/回差参数都不用重调。
# 只甩被抬起那一侧的耳朵；默认每次随机 4~5 下，EAR_FLAPS=0 可关掉。
# 行程 ±20°（左 110->130，右 70->50），与 servo_web 走路联动实测幅度一致。
EAR_FLAPS=${EAR_FLAPS:-$((4 + RANDOM % 2))}
if ((EAR_FLAPS < 0 || EAR_FLAPS > 6)); then
    printf '[ERROR] EAR_FLAPS 需在 0..6（不能多于嘴开合次数）\n' >&2
    exit 2
fi

case "$SIDE" in
    left)  PAN=130; EAR=E; EAR_OUT=130; EAR_REST=110; EAR_CN=左 ;;  # P 大 = 左转
    right) PAN=50;  EAR=X; EAR_OUT=50;  EAR_REST=70;  EAR_CN=右 ;;  # P 小 = 右转
    *) printf '[ERROR] 用法: %s left|right\n' "$0" >&2; exit 2 ;;
esac

CHANNELS=(H P E X G F S W M)
declare -A TARGET=(
    [H]=90 [P]=90 [E]=110 [X]=70
    [G]=100 [F]=100 [S]=100 [W]=100 [M]=135
)
declare -A LIMITS=(
    [H]="70 110" [P]="50 130" [E]="70 130" [X]="50 110"
    [G]="30 170" [F]="50 140" [S]="30 170" [W]="50 140"
    [M]="65 135"
)

ELAPSED_MS=0

if [[ $DRY != 1 ]]; then
    stty -F "$PORT" 9600 raw cs8 -parenb -cstopb \
        -crtscts -ixon -ixoff clocal -echo
    exec 3>"$PORT"
fi

trap 'printf "\n[停止] 不再发送新目标。\n"; exit 130' INT

# move 时长 通道:角度 ...  其余通道沿用上段目标
move() {
    local ms=$1 item channel angle bounds low high pulse frame wait_ms delay
    shift

    for item in "$@"; do
        channel=${item%:*}
        angle=${item#*:}
        bounds=${LIMITS[$channel]:-}
        if [[ -z $bounds || ! $angle =~ ^[1-9][0-9]{1,2}$ ]]; then
            printf '[ERROR] 无效目标 %s\n' "$item" >&2
            return 1
        fi
        read -r low high <<< "$bounds"
        if ((angle < low || angle > high)); then
            printf '[ERROR] %s 超出标定范围 %d-%d\n' "$item" "$low" "$high" >&2
            return 1
        fi
        TARGET[$channel]=$angle
    done

    printf -v frame '!M,%04d' "$ms"
    for channel in "${CHANNELS[@]}"; do
        pulse=$((1400 + (TARGET[$channel] - 90) * 10))
        printf -v frame '%s,%s%04d' "$frame" "$channel" "$pulse"
    done

    if [[ $DRY != 1 ]]; then
        printf '%s\n' "$frame" >&3
    fi
    printf '[TX] %s\n' "$frame"

    # 固件按 20ms 一帧取整
    wait_ms=$((((ms + 19) / 20) * 20 + GUARD_MS))
    ELAPSED_MS=$((ELAPSED_MS + wait_ms))
    if [[ $DRY != 1 ]]; then
        printf -v delay '%d.%03d' "$((wait_ms / 1000))" "$((wait_ms % 1000))"
        sleep "$delay"
    fi
}

printf '[动作] 转向%s + 抬头20 + 四眉全抬 -> 好奇 -> 嘴开合6次(%s耳甩%d下) -> 回中\n' \
    "$SIDE" "$EAR_CN" "$EAR_FLAPS"

# 1) 转向被抬起那侧，抬头 20°(H=110 上限)，四个眉毛一起抬到最高
#    外眉抬最高=30(下限)，内眉抬最高=140(上限)
move "$POSE_MS" P:$PAN H:110 G:30 F:140 S:30 W:140 E:110 X:70

# 2) 好奇表情：左外眉高、左内眉居中偏下；右外眉下、右内眉居中偏上
#    外眉小=高 -> G:55；内眉大=高 -> F:80(偏下)
#    右外眉大=下 -> S:145；右内眉 W:110(居中偏上)
move "$BROW_MS" G:55 F:80 S:145 W:110

# 3) 嘴巴开合 6 次（闭=135，开=85；走 50° 行程，留够加减速时间）
#    前 EAR_FLAPS 次同时甩被抬起那侧的耳朵：同一帧一起下发，两只舵机并行运动，
#    所以不额外加时间；剩下的次数只动嘴。另一侧耳朵全程保持静止位。
for ((i = 0; i < 6; i++)); do
    if ((i < EAR_FLAPS)); then
        move "$MOUTH_MS" M:85 "$EAR:$EAR_OUT"
        move "$MOUTH_MS" M:135 "$EAR:$EAR_REST"
    else
        move "$MOUTH_MS" M:85
        move "$MOUTH_MS" M:135
    fi
done

# 4) 补足到 5s，然后头回中、表情复位
if ((ELAPSED_MS < HOLD_TOTAL_MS)); then
    pad=$((HOLD_TOTAL_MS - ELAPSED_MS))
    printf '[保持] 还需 %d ms 到 5s\n' "$pad"
    move "$pad" M:135
fi

move "$POSE_MS" H:90 P:90 G:100 F:100 S:100 W:100 E:110 X:70 M:135
printf '[完成] 总时长约 %d ms，已回中\n' "$ELAPSED_MS"