#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
python3 servo_driver.py --port /dev/ttyS1 move 0 1500 1000
