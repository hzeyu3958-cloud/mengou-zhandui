#!/bin/bash
# 在 RDK X5 板端执行：升级 TROS + 安装基础依赖
# 用法: bash 01_setup_rdk_x5.sh
set -e

echo "== 1. 更新软件源并升级（含 TROS humble）=="
sudo apt update
sudo apt upgrade -y

echo "== 2. 确认 TROS humble =="
if ! apt show tros-humble >/dev/null 2>&1; then
    sudo apt install -y tros-humble
fi
apt show tros-humble | grep -E '^(Package|Version):'

echo "== 3. 基础工具 =="
sudo apt install -y git python3-pip python3-serial
pip3 install pyserial

echo "== 4. TROS 环境写入 bashrc =="
if ! grep -q '/opt/tros/humble/setup.bash' ~/.bashrc; then
    echo 'source /opt/tros/humble/setup.bash' >> ~/.bashrc
fi

echo "== 完成。重新登录或 source ~/.bashrc 后，用 ros2 topic list 验证 =="