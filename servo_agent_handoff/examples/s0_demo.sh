#!/bin/sh
set -eu
cd "$(dirname "$0")/.."

# 先停止，再回中，然后左右小步测试
python3 servo_driver.py --port /dev/ttyS1 stop
python3 servo_driver.py --port /dev/ttyS1 move 0 1500 1000
sleep 1
python3 servo_driver.py --port /dev/ttyS1 move 0 1600 800
sleep 1
python3 servo_driver.py --port /dev/ttyS1 move 0 1400 800
sleep 1
python3 servo_driver.py --port /dev/ttyS1 move 0 1500 800
