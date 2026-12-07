#!/bin/sh
set -eu
cd "$(dirname "$0")/.."

# 多路示例：按实际接线的通道修改
# S0 = 0, S1 = 1, S2 = 2 ...
python3 servo_driver.py --port /dev/ttyS1 stop
python3 servo_driver.py --port /dev/ttyS1 \
  multi 0:1500:1000 1:1500:1000
sleep 1
python3 servo_driver.py --port /dev/ttyS1 \
  multi 0:1600:800 1:1400:800
sleep 1
python3 servo_driver.py --port /dev/ttyS1 \
  multi 0:1500:800 1:1500:800
