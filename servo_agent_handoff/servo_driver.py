#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
servo_driver.py — 众灵 ZL-IS2 24 路舵机控制器 X5 端驱动
协议来源: docs/09_舵机协议.md（官方手册 20241230 + 串口例程实测）

串口: 默认 X5 40PIN UART1（物理脚 8/10）→ 板用户串口 4pin
      也可用 USB 转串口：--port /dev/ttyUSB0
接线: TX/RX 交叉，GND 共地，板上 5V 输出脚不接
参数: 115200 8N1，纯 ASCII 文本指令，无校验

⚠️ 安全：首次实测从中位 1500 小步偏移；软限位实测后写入 servo_map.yaml；
   机构未装配前允许全行程，装配后严禁超限位。

用法:
    python3 servo_driver.py move 0 1500 1000          # 单舵机: ID PWM 时间ms
    python3 servo_driver.py multi 0:1500:1000 1:1200:800
    python3 servo_driver.py stop                      # 全部急停
    python3 servo_driver.py stop 5                    # 5 号急停
    python3 servo_driver.py bias 5 +10                # 仅总线设备；PWM 舵机不要用
    python3 servo_driver.py group 0 10 1              # 动作组 G0000~G0010 ×1
    python3 servo_driver.py combo 1 5                 # 组合组 1 ×5
    python3 servo_driver.py reset                     # 软复位 $RST!
    python3 servo_driver.py raw '#001P1500T1000!'     # 原始指令
    python3 servo_driver.py sweep 1 500 2500 2000     # 1 号 500→2500 渐扫 2s（限位测试）
"""
import argparse
import re
import sys
import time

try:
    import serial
except ImportError:
    sys.exit("需要 pyserial: pip3 install pyserial")

PWM_MIN, PWM_MAX = 500, 2500
PWM_NEUTRAL = 1500
DEFAULT_PORT = "/dev/ttyS1"
DEFAULT_BAUD = 115200


class ZL24Board:
    """众灵 ZL-IS2 24 路舵机控制器串口驱动"""

    def __init__(self, port=DEFAULT_PORT, baud=DEFAULT_BAUD):
        self.ser = serial.Serial(port, baud, timeout=0.5)
        self._rx_buf = b""

    # ---- 底层 ----
    def send(self, cmd: str, wait_reply: float = 0.15) -> str:
        """发送一条 ASCII 指令（自动补 ! 结尾），返回期间收到的回传"""
        if not cmd.endswith(("!", "}", ">")):
            cmd += "!"
        self.ser.reset_input_buffer()
        self.ser.write(cmd.encode("ascii"))
        self.ser.flush()
        time.sleep(wait_reply)
        if self.ser.in_waiting:
            self._rx_buf += self.ser.read(self.ser.in_waiting)
        reply, self._rx_buf = self._rx_buf, b""
        return reply.decode("ascii", "replace").strip()

    @staticmethod
    def _frame(sid: int, pwm: int, t_ms: int) -> str:
        if not (0 <= sid <= 254):
            raise ValueError(f"servo id {sid} out of 000-254")
        if not (PWM_MIN <= pwm <= PWM_MAX):
            raise ValueError(f"pwm {pwm} out of {PWM_MIN}-{PWM_MAX}")
        if not (0 <= t_ms <= 9999):
            raise ValueError(f"time {t_ms} out of 0000-9999")
        return f"#{sid:03d}P{pwm:04d}T{t_ms:04d}!"

    # ---- 舵机控制 ----
    def move(self, sid: int, pwm: int, t_ms: int = 1000) -> str:
        return self.send(self._frame(sid, pwm, t_ms))

    def move_multi(self, items, t_ms: int = 1000) -> str:
        """items: [(sid, pwm), ...] 统一时间；或 [(sid, pwm, t_ms), ...]"""
        frames = "".join(
            self._frame(s, p, t) for s, p, t in
            [(i[0], i[1], i[2] if len(i) > 2 else t_ms) for i in items]
        )
        return self.send("{" + frames + "}")

    def stop(self, sid: int | None = None) -> str:
        return self.send(f"$DST:{sid}!" if sid is not None else "$DST!")

    def set_bias(self, sid: int, value: int) -> str:
        if abs(value) > 500:
            raise ValueError("bias max ±500")
        sign = "+" if value >= 0 else "-"
        return self.send(f"#{sid:03d}PSCK{sign}{abs(value):03d}!")

    # ---- 动作组 ----
    def run_group(self, start: int, end: int, times: int = 1) -> str:
        return self.send(f"$DGT:{start:04d}-{end:04d},{times}!")

    def run_combo(self, combo: int, times: int = 1) -> str:
        return self.send(f"$DKT:{combo},{times}!")

    def run_single_group(self, gid: int) -> str:
        return self.send(f"$DGS:{gid}!")

    # ---- 系统 ----
    def reset(self) -> str:
        return self.send("$RST!")

    def close(self):
        self.ser.close()

    # ---- 测试辅助 ----
    def sweep(self, sid: int, lo: int, hi: int, duration_s: float = 2.0, steps: int = 20):
        """限位测试: 渐进扫描。开始前确认机构无干涉！"""
        dt = max(duration_s / steps, 0.05)
        for pwm in [lo, hi] * steps:
            self.send(self._frame(sid, pwm, int(dt * 1000)))
            time.sleep(dt)
        self.move(sid, PWM_NEUTRAL, 500)


def main():
    ap = argparse.ArgumentParser(description="ZL-IS2 24路舵机控制器驱动")
    ap.add_argument("--port", default=DEFAULT_PORT)
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD)
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("move");  p.add_argument("id", type=int);  p.add_argument("pwm", type=int);  p.add_argument("t", type=int, nargs="?", default=1000)
    p = sub.add_parser("multi"); p.add_argument("items", nargs="+", help="id:pwm[:t] ...")
    p = sub.add_parser("stop");  p.add_argument("id", type=int, nargs="?")
    p = sub.add_parser("bias");  p.add_argument("id", type=int);  p.add_argument("value", type=int)
    p = sub.add_parser("group"); p.add_argument("start", type=int); p.add_argument("end", type=int); p.add_argument("times", type=int, nargs="?", default=1)
    p = sub.add_parser("combo"); p.add_argument("combo", type=int); p.add_argument("times", type=int, nargs="?", default=1)
    sub.add_parser("reset")
    p = sub.add_parser("raw");   p.add_argument("frame")
    p = sub.add_parser("sweep"); p.add_argument("id", type=int);  p.add_argument("lo", type=int);  p.add_argument("hi", type=int)
    p.add_argument("dur", type=float, nargs="?", default=2.0)

    a = ap.parse_args()
    board = ZL24Board(a.port, a.baud)
    try:
        if a.cmd == "move":
            print(board.move(a.id, a.pwm, a.t) or "sent")
        elif a.cmd == "multi":
            items = [tuple(int(x) for x in it.split(":")) for it in a.items]
            print(board.move_multi(items) or "sent")
        elif a.cmd == "stop":
            print(board.stop(a.id) or "sent")
        elif a.cmd == "bias":
            print(board.set_bias(a.id, a.value) or "sent")
        elif a.cmd == "group":
            print(board.run_group(a.start, a.end, a.times) or "sent")
        elif a.cmd == "combo":
            print(board.run_combo(a.combo, a.times) or "sent")
        elif a.cmd == "reset":
            print(board.reset() or "sent")
        elif a.cmd == "raw":
            print(board.send(a.frame) or "sent")
        elif a.cmd == "sweep":
            print(f"sweep id={a.id} {a.lo}->{a.hi} in {a.dur}s — Ctrl+C 停止")
            board.sweep(a.id, a.lo, a.hi, a.dur)
    finally:
        board.close()


if __name__ == "__main__":
    main()
