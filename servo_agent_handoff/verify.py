#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""串口自检：检查 /dev/ttyS1 是否能以 115200 8N1 打开。"""

import argparse
import glob
import os
import sys

try:
    import serial
except ImportError:
    print("[FAIL] 缺少 pyserial")
    print("       安装：sudo apt install python3-serial")
    print("       或：  pip3 install pyserial")
    sys.exit(1)


def main() -> int:
    ap = argparse.ArgumentParser(description="ZL-IS2 串口自检")
    ap.add_argument("--port", default="/dev/ttyS1", help="默认 /dev/ttyS1")
    ap.add_argument("--send-center", action="store_true",
                    help="自检通过后发送 S0 回中 #000P1500T1000!")
    a = ap.parse_args()

    print(f"port: {a.port}")
    print(f"pyserial: {serial.__version__}")

    if not os.path.exists(a.port):
        print(f"[FAIL] {a.port} 不存在")
        print("       当前串口：", glob.glob("/dev/ttyS*"))
        print("       USB 串口：", glob.glob("/dev/ttyUSB*") or "无")
        print("       如果使用 CH340，请确认 /dev/ttyUSB0 是否存在")
        return 2

    try:
        ser = serial.Serial(a.port, 115200, timeout=0.5)
    except PermissionError:
        print("[FAIL] 串口权限不足")
        print("       sudo usermod -aG dialout $USER")
        print("       重新登录，或使用 sudo 运行")
        return 3
    except serial.SerialException as e:
        print(f"[FAIL] 串口打开失败: {e}")
        return 4

    try:
        print("[OK] serial open 115200 8N1")
        if a.send_center:
            cmd = "#000P1500T1000!"
            ser.write(cmd.encode("ascii"))
            ser.flush()
            print(f"[OK] sent center: {cmd}")
            print("     请确认 S0 舵机是否动作")
        else:
            print("[OK] 自检完成（未发送动作）")
            print("     要发送 S0 回中，加 --send-center")
    finally:
        ser.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
