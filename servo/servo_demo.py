#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""servo_demo — 舵机演示/标定 CLI（M1 验收：单路点动、扫掠、回中）

示例：
  python3 servo_demo.py list                     # 查看通道与限位
  python3 servo_demo.py center                   # 全部回中
  python3 servo_demo.py jog demo_a --deg 90      # 单路到 90°（阻塞到位）
  python3 servo_demo.py jog demo_a --us 1800     # 直接给脉宽（标定限位用）
  python3 servo_demo.py sweep demo_a --loops 2   # 0→180→0 扫掠
  python3 servo_demo.py center --dry-run         # 无舵机/无引脚也能跑
"""
import argparse
import sys
import time

from servo_driver import DEFAULT_MAP_PATH, ServoDriver, ServoError


def main():
    ap = argparse.ArgumentParser(description="DCDC 舵机演示 CLI")
    ap.add_argument("--map", default=DEFAULT_MAP_PATH, help="servo_map.yaml 路径")
    ap.add_argument("--dry-run", action="store_true", help="只打印脉宽，不驱电")
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("list", help="列出通道/限位/当前状态")
    sub.add_parser("center", help="全部回中（阻塞到位）")

    p = sub.add_parser("jog", help="单路点动")
    p.add_argument("id")
    p.add_argument("--deg", type=float, help="目标角度（0..180）")
    p.add_argument("--us", type=int, help="目标脉宽 µs（标定用）")

    p = sub.add_parser("sweep", help="全程扫掠 0→180→0")
    p.add_argument("id")
    p.add_argument("--loops", type=int, default=1)
    p.add_argument("--pause", type=float, default=0.5, help="端点停顿秒")

    args = ap.parse_args()
    dry = args.dry_run or None

    try:
        drv = ServoDriver(map_path=args.map, dry_run=dry)
    except ServoError as ex:
        print(f"[配置错误] {ex}")
        sys.exit(2)

    if args.cmd == "list":
        print("\n".join(drv.describe()))
    elif args.cmd == "center":
        print("回中…")
        drv.center()
        print("完成")
    elif args.cmd == "jog":
        if args.deg is None and args.us is None:
            ap.error("jog 需要 --deg 或 --us")
        if args.us is not None:
            print(f"{args.id} → {args.us}µs …")
            drv.move_to(args.id, args.us, is_angle=False)
        else:
            print(f"{args.id} → {args.deg}° …")
            drv.move_to(args.id, args.deg, is_angle=True)
        print("到位")
    elif args.cmd == "sweep":
        for _ in range(args.loops):
            for deg in (0, 180):
                print(f"{args.id} → {deg}°")
                drv.move_to(args.id, deg)
                time.sleep(args.pause)
        drv.center()
        print("扫掠完成，已回中")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n中断")
    except ServoError as ex:
        print(f"[舵机错误] {ex}")
        sys.exit(1)
