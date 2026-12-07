#!/bin/bash
# 在 RDK X5 板端执行：拉取核心代码仓到 ~/robot_head_ws/src
# 板端访问 GitHub 慢时：在 PC 上拉好后 scp 过来，或改用 atomgit 镜像地址
set -e

WS=~/robot_head_ws/src
mkdir -p "$WS"
cd "$WS"

clone_if_absent() {
    local dir="$1"; shift
    if [ -d "$dir/.git" ]; then
        echo "== $dir 已存在，跳过 =="
    else
        git clone "$@"
    fi
}

echo "== rdk_model_zoo (rdk_x5 分支, 需 RDK OS >= 3.5.0) =="
clone_if_absent rdk_model_zoo -b rdk_x5 https://github.com/D-Robotics/rdk_model_zoo.git

echo "== hobot_mipi_cam (GS130W 双目采集) =="
clone_if_absent hobot_mipi_cam https://github.com/D-Robotics/hobot_mipi_cam.git

echo "== hobot_dnn (BPU 推理底层) =="
clone_if_absent hobot_dnn https://github.com/D-Robotics/hobot_dnn.git

echo "== 完成。目录: $WS =="
ls -1 "$WS"