#!/usr/bin/env bash
set -euo pipefail

PORT=/dev/ttyS1
CHANNELS=ABCDEFGHIJKLMNOPQRSTUVWX
JOINTS=(1 21 13 7 19 6 23 5 24 8 16)

declare -A REST=(
    [1]=100 [21]=100 [13]=135 [7]=100 [19]=100 [6]=100
    [23]=100 [5]=110 [24]=70 [8]=90 [16]=90
)
declare -A LIMITS=(
    [1]="60 140" [21]="60 140" [13]="40 135"
    [7]="30 170" [19]="30 170" [6]="50 140" [23]="50 140"
    [5]="70 110" [24]="70 110" [8]="70 110" [16]="50 130"
)

# 每行格式：名称 过渡毫秒数 舵机编号 角度 [舵机编号 角度 ...]
# 悲伤和愤怒按用户确认的眉毛端点设置。
# 其余表情是按参考图写的试演值，效果可以现场微调。
declare -A PRESET=()
names=()
while read -r name row; do
    [[ -n $name ]] || continue
    names+=("$name")
    PRESET["$name"]=$row
done <<'PRESETS'
中性 1200
悲伤 1200 7 170 19 170 6 140 23 140
愤怒 1200 7 30 19 30 6 50 23 50
微笑 1200 1 120 21 80
惊讶 700 13 65 7 65 19 65 6 125 23 125
歪头好奇 1500 8 100 16 105 7 80 6 115
怒视 1000 7 55 19 55 6 60 23 60 1 90 21 110
委屈 1500 7 140 19 140 6 125 23 125 1 85 21 115
平静 1200 6 90 23 90
无辜 1200 7 80 19 80 6 120 23 120 1 108 21 92
难过 1800 7 160 19 160 6 135 23 135 1 80 21 120
会心 1200 7 60 6 120 19 115 23 95 1 112 21 88
审视 1200 7 140 19 140 6 60 23 60 1 95 21 105
大笑 900 7 55 19 55 6 130 23 130 13 55 1 120 21 80
担心 1500 5 80 24 100 7 120 19 120 6 130 23 130 1 85 21 115
得意 1400 16 105 7 60 6 120 19 110 23 100 1 115 21 85 24 100
吃惊 700 7 50 19 50 6 135 23 135 13 45 1 105 21 95
嫌弃 1200 7 150 19 150 6 55 23 55 1 85 21 115 16 80
害羞 1500 8 80 5 80 24 100 7 110 19 110 6 115 23 115 1 108 21 92
思考 1500 16 105 7 65 6 120 19 110 23 100 24 100
困 1600 13 50 8 80 7 140 19 140 6 60 23 60 5 80 24 100
PRESETS

stty -F "$PORT" 9600 raw cs8 -parenb -cstopb \
    -crtscts -ixon -ixoff clocal -echo
exec 3>"$PORT"
trap 'printf "%s\n" "!STOP" >&3; exit 130' INT

printf '可用表情：%s\n' "${names[*]}"
printf '输入表情名，或输入 list 查看、q 退出。\n'

while IFS= read -r -p '表情> ' name; do
    case "$name" in
        q) break ;;
        list) printf '%s\n' "${names[*]}"; continue ;;
        '') continue ;;
    esac

    row=${PRESET[$name]:-}
    if [[ -z $row ]]; then
        printf '没有这个表情，输入 list 查看。\n'
        continue
    fi
    read -r -a fields <<< "$row"

    if [[ ! ${fields[0]} =~ ^[0-9]{1,5}$ ]] ||
       (( ${#fields[@]} % 2 == 0 )); then
        printf '[ERROR] %s 的表情数据格式有误。\n' "$name" >&2
        continue
    fi
    duration=$((10#${fields[0]}))
    if (( duration < 20 || duration > 60000 )); then
        printf '[ERROR] 时长须为 20–60000 ms。\n' >&2
        continue
    fi

    declare -A targets=()
    for id in "${JOINTS[@]}"; do
        targets[$id]=${REST[$id]}
    done

    valid=1
    for ((i = 1; i < ${#fields[@]}; i += 2)); do
        if [[ ! ${fields[i]} =~ ^[0-9]{1,2}$ ||
              ! ${fields[i+1]} =~ ^[0-9]{1,3}$ ]]; then
            valid=0
            break
        fi
        id=$((10#${fields[i]}))
        angle=$((10#${fields[i+1]}))
        limits=${LIMITS[$id]:-}
        if [[ -z $limits ]]; then
            valid=0
            break
        fi
        read -r low high <<< "$limits"
        if (( angle < low || angle > high )); then
            valid=0
            break
        fi
        targets[$id]=$angle
    done

    if (( ! valid )); then
        printf '[ERROR] %s 有无效通道或角度超限，整条指令未发送。\n' "$name" >&2
        continue
    fi

    frame="!M,$duration"
    for id in "${JOINTS[@]}"; do
        pulse=$((1400 + (targets[$id] - 90) * 10))
        channel=${CHANNELS:$((id - 1)):1}
        printf -v frame '%s,%s%04d' "$frame" "$channel" "$pulse"
    done

    printf '%s\n' "$frame" >&3
    printf '[TX] %s | %s\n' "$name" "$frame"
done
